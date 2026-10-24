/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestIk.cpp
 *  模块:   tests / Unit（L2 单元层）/ ik（L8 机床运动学）
 *  职责:   对 src/IK/ 的正逆运动学做**往返数值**断言（FK∘IK = 恒等）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **IK 与 FK 互为验证工具**（`IK.h` 的 @note）：刀路里存的是刀尖位置 +
 *      刀轴向量，关节角是选定机床后才解出来的。故"解出来的角度代回正运动学
 *      是否还原原刀位"是本层**唯一**能同时钉住两侧实现的判据——只测 IK 的
 *      自洽（角度落在区间内）或只测 FK 的自洽（输出是个合法位姿）都不够。
 *
 *      **往返的构造方式**（本用例的核心手法）：不手工编造目标刀位，而是
 *      ① 用 FK 从**已知的关节角**生成 (tip, axis)，② 把这对值喂给 IK，
 *      ③ 再用 IK 解出的关节角走一次 FK，④ 比较两次 FK 的输出。
 *      这样期望值来自**正运动学本身**（无外部权威解可比），而"两次 FK 必相等"
 *      是一条**解析上必须成立**的恒等式。手工编造目标刀位则不行——那样只能
 *      测到"IK 返回了一个看起来合法的解"，测不到"它解的是不是原来那个解"。
 *
 *      **容差依据**：负责人在 T-T 五轴机上实测的往返偏差为
 *      **刀尖 1.46e-14 mm / 刀轴 0.000000°**（见《23 篇》D-35 附带记录）。
 *      本用例取 **1e-9 mm / 1e-9°**，比实测基线宽 5 个数量级（足以吸收不同
 *      平台与编译器的浮点差异），又远严于任何工程容差——它是**浮点噪声量级**的
 *      判据，不是"差不多就行"。
 *
 *      **三轴机的刀轴是机床属性，不是刀路属性**（ADR-5）：三轴机的 IK 退化为
 *      恒等映射，链的零位刀轴即其唯一可达刀轴；目标刀轴与之不匹配即无解
 *      （`XN_MACH_LIMIT`），而不是"解出一个歪的刀轴来"。这条单独断言。
 *
 *      **D-88：非有限浮点入参必被拒**（rev3 新增）。审计方法论沿用 D-88 的
 *      **"探针优先于读码"**：每条判定都来自**实际喂值后的真实返回码**，不采信
 *      读码推断；出参埋 `0x5A5A5A5A` 哨兵验"失败不改写出参"。被钉住的四个
 *      缺口（修复前实测：NaN / ±Inf 一律返回 `XN_OK` **且出参被改写**）：
 *      ① `XnIk_Forward` 的关节角无逐元素校验 ⇒ NaN 进 FK 链连乘 ⇒ **位姿失真**
 *      （而 NaN 与任何值的比较恒为 false ⇒ 后续判据**静默失效**）；②
 *      `XnSingular_Distance` 的刀轴无校验 ⇒ NaN 穿进 `acos(|dot|)` ⇒ 奇异距离
 *      变 NaN（"奇异距离恒非负"的不变量失效）；③ `XnSingular_Resolve` 的上一刀位
 *      关节角无逐元素校验 ⇒ NaN 被**原样回填**进 `joints[]` ⇒ 被锁轴角速度出现
 *      NaN 跳变（NC 只写角度、不写角速度 ⇒ 该跳变在程序里**不可见**）；④
 *      `XnIkXf_SwappedWcs` 的预旋转角与附加平移无校验 ⇒ NaN 写进工件坐标系 ⇒
 *      后处理写出的 G54 轴向是 NaN ⇒ "工件转了但程序没转"。
 *
 *      **W86 P0：两条"门禁看不见"的路径**——① `XnIk_LinSolve` 的形参是**非
 *      const** 指针 ⇒ 门禁按"出参方向"把它**排除** ⇒ `XnKinChain` / `XnJoint`
 *      的浮点在这条路径上**从未被审计**（改前实测：`chain.toolFrame.origin.x =
 *      NaN` ⇒ `XN_OK` 且 `ctx->value[0]` = NaN（0x7ff8000000000000）⇒ **NaN
 *      进刀路 ⇒ NaN 进 NC**；`chain.joints[0].origin.x = NaN` ⇒ 同）；②
 *      `XnSingular_Distance` 的链由**调用方**给出 ⇒ "建机期已逐字段校验"这条
 *      推理**对它不成立**（改前实测：`joints[0].dir.x = NaN` ⇒ `XN_OK` 且
 *      `*outDeg` = **90.0**——NaN 参与 `d < best` 比较恒假 ⇒ "最小角距"永不
 *      更新 ⇒ 报出"离奇异最远"的**假安全**信号；D-98：**漏报 = 过切**）。
 *      处置：非有限 ⇒ `XN_BAD_PARAM`，**置于任何落笔之前** ⇒ 出参逐字节未改写；
 *      合法路径**逐位不变**（精确可表示量用**位模式**硬判据）；**不读 ⇒ 不判**
 *      （`minT` / `maxT` / 平移关节的 `dir` 等）⇒ 不误拒。
 *
 *      **W89 P0：两条"直调路径"的非有限守卫**——① **七个 `XnIk_Rot*` 旋转核**
 *      （共用前置 `sRotCtxCheck` **一处**覆盖七核）：树内 `ctx` 来自机床链
 *      （建机期已校验）⇒ 树内无危害，但**外部直调**可喂 NaN ⇒ 候选角变 NaN 而
 *      `status` 仍报 `XN_IK_OK` ⇒ **又一处假安全**（D-98：漏报 = 过切）。改前
 *      实测：`target.x = NaN` ⇒ `XN_OK` + `out->status = XN_IK_OK` +
 *      `out->angle[0][0]` = NaN（0x7ff8000000000000）⇒ **NaN 进刀路 ⇒
 *      NaN 进 NC**；② **`XnIk_VerifyFk`**（FK 往返校核，本层唯一自检）：非有限
 *      ⇒ `axisErr` / `posErr` 变 NaN ⇒ 调用方"误差 <= 容差"比较恒假 ⇒
 *      **假安全**（改前实测：`tip.x = NaN` ⇒ `XN_OK` + `posErr` = NaN；且
 *      `joints[0] = NaN` 时 NaN 被 FK 的 `len > kTiny` 取 +Z 兜底吞掉 ⇒
 *      `axisErr` 报出貌似正常的 17.963860129831343° ⇒ **连诊断位都看不见**）。
 *      处置：非有限 ⇒ `XN_BAD_PARAM`，**置于任何落笔之前** ⇒ 出参逐字节未改写
 *      （哨兵）；**不读 ⇒ 不判**（反向判据：`rot[2].dir` / `prev[]` / `tolDeg` /
 *      `joints[nJoints..]` 等不被读的浮点 ⇒ 非有限**不拒**；构型不符时既有错误码
 *      `XN_MACH_TOPO_BAD` **一字不动**）。
 *
 *      **判据是加强不是放松**：除"非有限被拒"外，本组还断言 **① 失败时出参
 *      逐字节未改写**（哨兵）、**② 合法入参的返回值与出参逐位等于修复前实测
 *      基线**（位模式常量，见文件末尾 `RunNonFiniteInputRejected` 内的登记）——
 *      即"修复只加校验、不动合法路径的数值行为"。该断言体**并入已登记的**
 *      `Unit.IkFailureContract` 用例（而非新增用例）：`TestMain.cpp` 的用例
 *      声明清单是全仓共享文件（W49 / W50 同在改），新增用例须改它 ⇒ 本组
 *      **不跨组改文件**。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Store.h、
 *           XN/Core/Thread.h、XN/Core/Mem.h、XN/IK/IK.h、XN/IK/Inverse.h、
 *           XN/IK/PostXf.h、XN/IK/Singular.h、XN/Machine/Machine.h、
 *           XN/Motion/Toolpath.h
 *  导出:   用例 Unit.IkThreeAxisAnalytic / Unit.IkFkIkRoundTrip /
 *          Unit.IkFailureContract / Unit.IkBatchPathLongToolpathStackSafety /
 *          Unit.IkBatchPathBadPointContract
 *          （`RunNonFiniteInputRejected` / `RunIncrementalRotationStep` /
 *            `RunIncrementalTravelLimit` / `RunPreRotationZeroToolAxis` /
 *            `RunSolvePathFacadeContract` /
 *            `RunSolvePathFacadeFailureContract` 是**用例内部的断言体**，
 *            非用例 ⇒ 不登记于 `TestMain.cpp` 的用例声明清单
 *            ——该清单是全仓共享文件）
 *  不变量: FK(IK(FK(q))) 的刀尖与刀轴与 FK(q) 一致（在 1e-9 容差内）；
 *          批量解算的逐刀位结果与逐点解算**逐位相同**（`memcmp` 比位模式），
 *          且 `XnIkPathStat` 与逐点解算的聚合一致；非有限浮点入参 ⇒
 *          `XN_BAD_PARAM` 且出参逐字节未改写；**批量路径的逐元素版本头口径与
 *          单点路径一致**（旧尺寸 ⇒ `XN_BAD_PARAM` 且 `out`/`stat` 逐字节
 *          未改写；未预置（0）⇒ 沿用现状；相符 ⇒ 正常）
 *          **公开门面 `XnIk_SolvePath` 的就地回填**（A/B/C 恒取链中**物理串联
 *          序**的旋转关节角、≤3 个 ⇒ **不是** `joints[3..5]`；`jointValid`
 *          置位）、**计数**（`nOk`/`nBad`/`nLocked`；`nOk+nBad` == 刀路长度；
 *          `nBad>0` ⇒ `XN_MACH_LIMIT`）、**块内增量播种**（跨块长 32 的刀位与
 *          逐点解**逐位相同**、块缝步长 ≤ 30°）
 *  线程:   单线程（测试工具；实体表为分区隔离，本用例单分区单线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev14 W3ik：为**批量 IK 入口 `XnIk_SolvePath`** 补**判据级**
 *                    单元测试覆盖（**未新增用例名**、**未新建测试文件**、
 *                    **未改 `tests/Framework/TestMain.cpp`**）。
 *                    ★ **口径订正（负责人 2026-10-24 更正）**：HEAD 的
 *                    `tests/Unit/TestIk.cpp` **早已在调** `XnIk_SolvePath`
 *                    （`:1046` / `:1842` / `:2566` 三处 ＋ `:4965` 的
 *                    `XnIk_SolvePathDetail`）⇒ ⇒ 本条路径的**功能覆盖一直有**，
 *                    **从未被性能门禁测量过**；本波 bench 把 K-01 切到它 ⇒
 *                    是**补性能门禁覆盖**，**不是**补功能覆盖。
 *                    ★ **去重（对 HEAD 的既有调用点）**：逐条比对
 *                    `git show HEAD:tests/Unit/TestIk.cpp` ⇒ 删掉**完全重复**的
 *                    断言：① **计数**判据（`XN_OK` ＋ `nOk`/`nBad`/`nLocked`）
 *                    HEAD 的 `:1046` 已在 **T-T** 上钉过 ⇒ 本组**只在 T-H** 上
 *                    跑（T-H 在 HEAD 里**零覆盖**，且是 G6 的 K-01 本轮起度量的
 *                    机型）；② `tolDeg = NaN` 的「返回码 ＋ 三计数未改写」HEAD 的
 *                    `:2566` 已钉 ⇒ 本组那一格**只**判新增的「刀路**逐字节未改写**」
 *                    （HEAD 的 ⑩b 根本没查刀路）。**语义相近但判据不同的全部保留**
 *                    并在原地注明差异点。
 *                    保留并新增的**判据级**覆盖（HEAD 一处都没有）：**就地回填**
 *                    （A/B/C 恒取链中**物理串联序**的旋转关节角、≤3 个 ⇒
 *                    **不是** `joints[3..5]`；`jointValid` 置位；**哨兵**证明
 *                    「确实被改写」；A/B/C 落在对应旋转关节的**行程区间**内）、
 *                    **块内增量播种**（跨块长 32 ⇒ 与逐点解**逐位相同**、块缝步长
 *                    ≤ 30°）、**机械不可达 ⇒ `XN_MACH_LIMIT`**（走**公开门面**；
 *                    HEAD 的坏点用例走**明细入口**）、**失败不改写出参**
 *                    （`work` 帧**十二个**分量 × {NaN,+Inf,−Inf} ＋ `tolDeg` 的
 *                    `±Inf` ＋ `prev[]` ＋ 版本头不符 ⇒ `XN_BAD_PARAM`，三计数
 *                    哨兵未改写、**刀路逐字节未改写**）、**前置条件**
 *                    （`tp==nullptr` ⇒ `XN_BAD_PARAM`；`opts` 与三个计数出参
 *                    **可空**；空刀路 ⇒ `XN_OK` + 全 0）。
 *      2026-10-23  rev13 W257b：并入两段新断言体（**未新增用例名**、**未改
 *                    `tests/Framework/TestMain.cpp`**、**未新建测试文件**）——① 第 ⑩ 节：
 *                    **跨两块接缝**的可判别实例（67 点：块 0 ＝ (80,80)、块 1 ＝
 *                    (130,80) ⇒ 主支超行程、块 2 ＝ (80,80)）⇒ 全段最优 **300** vs
 *                    分块 **360**（gap **60 度**）⇒ 钉住「回溯遍的**跨块前驱传递**
 *                    必须跨两处接缝正确」（若回溯遍与前向遍不逐位相同 ⇒ 实现会回落
 *                    分块 DP ⇒ 本用例拿到 360 而非 300 ⇒ **转红**）；② 第 ⑪ 节：
 *                    **失败路径逐位不变**的回归钉（40 点 McPath 刀路、刀位 2 换成
 *                    不可达位姿 ⇒ 全段 DP 断链 ⇒ 回落现行分块 DP ⇒ `nOk` ＝ 8、
 *                    `nBad` ＝ 32、`turnTotal` ＝ 155.69230769230776，期望值取自
 *                    **改前实测**（提交态 HEAD 同实例逐点比对**逐位相同**）⇒ 钉住
 *                    「有点不可解时的行为与改前逐位一致」。另在第 ⑨ 节加一条
 *                    `XN_NOTE` 打印 `turnTotal` 的 `%.17g` 实测值（250.00000000000003）。
 *      2026-10-23  rev12 W255：并入「**跨块边界的贪心 ≠ 全段最优**」的**可判别
 *                    实例**（断言体第 ⑨ 节；**未新增用例名**、**未改
 *                    `tests/Framework/TestMain.cpp`**）：35 点 T‑T 实例（块 0 的 32 点
 *                    取 `(B,C)=(80,80)`、块 1 的 3 点取 `(130,80)` ⇒ 块 1 首点的**主支
 *                    超行程** ⇒ 被迫换族）⇒ 分块实现 **310** vs **全段最优 250**
 *                    （gap **60 度**）⇒ 钉住《09 篇》§6.2 的「**整段最小，非逐点**」
 *                    （对应 `src/IK/Inverse.cpp` rev20 的全刀路单次全局 DP）。
 *      2026-10-22  rev11 W215：并入 **D4（零位刀轴预旋转到 +Z）** 的断言体
 *                     `RunPreRotationZeroToolAxis`（**未新增用例名**、**未新建
 *                     测试文件**、**未改 `tests/Framework/TestMain.cpp`**）——
 *                     闭式核的规范形式假定「零位刀轴 = +Z」⇒ **卧式机**（零位刀轴
 *                     = +X）解出的姿态**恒偏 90°** ⇒ FK 往返校核（真链）把错姿态
 *                     候选**全部剔除** ⇒ 「**全不可解**」。断言体**并入既有用例**
 *                     `Unit.IkFkIkRoundTrip`（夹具归调用方）。钉住五条契约：
 *                     ① **可达姿态必解出**（修前全不可解 ⇒ 变红）；② **往返自洽**
 *                     （FK∘IK = 恒等）；③ **确定性**（同输入两次跑**逐位相同**，
 *                     比位模式）；④ **真不可达仍报 `XN_MACH_LIMIT`**（**不静默
 *                     降级**、**不裁剪**）；⑤ **分支等价性**（预旋转只是**换坐标**、
 *                     不是换解 ⇒ 与「R 旋转等价机」的解**逐位相同** ⇒ 顺带钉住
 *                     「R 必须是**最小旋转**」）。另钉「**立式机逐位不变**」：
 *                     零位刀轴 = +Z 时 `R = I` ⇒ 库内**不碰任何数值** ⇒ 解恒为
 *                     全零（位模式常量，取**修前库**实测基线）。
 *      2026-10-22  rev10 W210：并入 `XnSingular_Distance` 的**链侧关节类型枚举
 *                     值域守卫**断言（**未新增用例名**，并入既有用例）——`joints[j].type`
 *                     是**宿主可写**的公共枚举字段（链由**调用方**给出）⇒ 域外取值
 *                     **一读即 UB**（D-109 ③）⇒ 域外 ⇒ `XN_BAD_PARAM` + `*outDeg`
 *                     哨兵**逐字节未改写**。**注入手法**：**按位**写 99 / -1
 *                     （**不写** `= 99`——把越界整数转成枚举**本身就是第二处 UB**）。
 *      2026-10-22  rev9  W205（D-212 ② 第一步）：**增量路径
 *                    `XnIk_SolveIncremental` 的三处契约断言**——**并入既有用例**
 *                    （`Unit.IkFkIkRoundTrip` 的断言体 `RunIncrementalRotationStep`
 *                    ＋ `Unit.IkFailureContract` 的断言体 `RunIncrementalTravelLimit`），
 *                    **未新增用例名**、**未新建测试文件**、**未改
 *                    `tests/Framework/TestMain.cpp`**：
 *                    ① **D-ω1（伪逆漏乘 `Aᵀ`）**——旋转增量必须落在**正确的
 *                    关节**（残余绕 joint1（X）⇒ 增量落 joint1，且 joint0（Y）
 *                    **分毫不动**）；改前恰好相反（落在 joint0、`appliedJ1 = 0`）；
 *                    ② **D-ω2（弧度当度）**——**量纲比**（需要的转角 ÷ 实际施加
 *                    的转角）＝ **1.0**；改前是 **57.29578**（＝180/π）；
 *                    ③ **D-ω3（关节行程）**——超行程输入（X = 900 mm，限 ±500）
 *                    ⇒ 增量入口**报错**且与主路径**同款既有错误码**
 *                    `XN_MACH_LIMIT`（改前是 **`XN_OK`** ＋ `joints[2] = 900`
 *                    ⇒ 报成功却不可执行 ⇒ 违反公共头不变量「超限解一律报错而
 *                    不裁剪」）；且**不裁剪**、行程内的合法输入**不被误伤**
 *                    （X = 499 ⇒ 仍 `XN_OK` 且关节值 499）。
 *                    ④ **结果自洽**：增量解过**公开** `XnIk_VerifyFk` 的 FK 往返
 *                    校核（刀轴误差 <= 1e-8 度：改前 ≈ 完整残余 ⇒ 判红；位置误差
 *                    <= 1e-6 mm：平移步是**精确线性解** ⇒ 两边都 ≈ 0）。
 *      2026-10-21  rev8  W126 / D-161 ①：**批量路径的逐元素版本头校核**——
 *                    **并入既有用例**（`Unit.IkFailureContract` 的断言体
 *                    `RunNonFiniteInputRejected` 的第 ⑳ 段），**未新增用例名**、
 *                    **未新建测试文件**、**未改 `tests/Framework/TestMain.cpp`**：
 *                    ① 预置**旧尺寸 112** ⇒ **`XN_BAD_PARAM`**（**与单点路径
 *                    `XnIkXf_SolveMove` 同码**）+ `out` 数组与 `stat` 出参
 *                    **逐字节未改写**（**预检遍零写入**）+ `req.nOut` 未改写 +
 *                    刀路**不被就地回填**；
 *                    ② **逐元素**语义（第 0 个相符、第 1 个旧尺寸 ⇒ 仍拒）；
 *                    ③ 预置 **0**（未预置）⇒ **正常**（引擎代写当前布局）；
 *                    ④ 预置 **120**（相符）⇒ **正常**；且 ③ 与 ④ 的解算结果
 *                    **逐字节相同** ⇒ 新判据**不改变**既有行为。
 *      2026-10-20  rev6  W89 P0：并入七个 `XnIk_Rot*` 旋转核（共用前置**一处**
 *                    覆盖七核）与 `XnIk_VerifyFk` 的非有限守卫断言——坏值 ⇒
 *                    `XN_BAD_PARAM` + 出参哨兵逐字节未改写；合法路径**逐位不变**
 *                    （旋转角用容差 1e-9、精确量用位模式）+ **反向判据**（不读 ⇒
 *                    不判）+ 既有错误码 `XN_MACH_TOPO_BAD` 一字不动。
 *      2026-10-20  rev5  W86 P0：并入 `XnIk_LinSolve`（`ctx` + 链侧浮点）与
 *                    `XnSingular_Distance`（链侧 `dir`）的非有限守卫断言——坏值
 *                    ⇒ `XN_BAD_PARAM` + 出参哨兵逐字节未改写；合法路径**逐位不变**
 *                    （精确可表示量用位模式硬判据）+ **反向判据**（不读 ⇒ 不判）。
 *      2026-10-20  rev1  初版（W27 测试组：L8 运动学的 FK/IK 往返数值断言）
 *      2026-10-20  rev4  D-94：补 `XnIkOpts` / `XnIkXf` 的非有限浮点入参矩阵
 *                    （`XnIk_Solve` / `XnIk_SolveDetail` / `XnIk_SolveIncremental`
 *                    / `XnIkXf_SolveMove` / `XnIkXf_ApplyPoint` / `XnIkXf_ApplyAxis`
 *                    / `XnIkXf_SolvePath` / `XnIk_SolvePath` 八个入口）——
 *                    非有限 ⇒ `XN_BAD_PARAM`；出参哨兵未改写；批量入口的
 *                    **刀路不被就地回填**；合法路径逐位等于修复前基线
 *      2026-10-20  rev2  W41 P0 回归：长刀路（33 / 100 / 10000 Move）的栈安全、
 *                    批量 vs 逐点**逐位一致**、统计自洽；坏点失败契约
 *      2026-10-20  rev3  D-88：NaN / ±Inf 入参必被拒（`XN_BAD_PARAM`）+ 失败
 *                    不改写出参（哨兵）+ 合法路径逐位等于修复前基线
 *      2026-10-20  rev6  W103：**D-94 第三类浮点入参审计（`XnMove` 承载，IK 侧
 *                    16 键：`XnIkXf_SolveMove`）**——并入既有用例
 *                    （`Unit.IkFailureContract` 的断言体 `RunNonFiniteInputRejected`），
 *                    **未新增用例名**：
 *                    ① `pt` 三分量 + `axis` 三分量 ⇒ **PRE-EXISTING**：本入口**只**
 *                    把这两个字段交给 `XnIk_SolveDetail`，而该被委派入口**既有**守卫
 *                    `xn_ik::Vec3Finite(*tip)` / `Vec3Finite(*axis)`
 *                    （`src/IK/Inverse.cpp`）逐分量拒非有限 ⇒ `XN_BAD_PARAM`；本入口
 *                    **原样透传**状态码且在写 `*out` **之前**返回 ⇒ 出参哨兵**逐字节
 *                    未改写**（实测）。**既有守卫的判据与错误码一字不动**（D-102 ①）
 *                    ⇒ **不加**冗余守卫（无收益）。
 *                    ② 其余 10 键（关节角 `a`/`b`/`c`、`center` 三分量、`feed`、
 *                    `rpm`、`rpmMax`、`radius`）**零读点** ⇒ **NA**：非有限**不拒**
 *                    （**反向判据**：仍 `XN_OK` 且出参与合法基线**逐字节相同**）。
 *      2026-10-20  rev7  W111 / D-149（0.2.0 清单第 8 项后半）：**逐刀位工位号**
 *                    `XnIkMoveSolve.station` 的断言——**并入既有用例**
 *                    （`Unit.IkFailureContract` 的断言体 `RunNonFiniteInputRejected`
 *                    的第 ⑲ 段），**未新增用例名**、**未新建测试文件**：
 *                    ① 批量解算按 `XN_LINK_STATION` 标记回填工位号——**0 个标记**
 *                    全 -1、**1 个标记** {-1,-1,0,0,0,0}、**2 个标记**
 *                    {-1,0,0,0,1,1}（**标记本身属新工位**；标记**之前**为 -1）；
 *                    ② **单点入口** `XnIkXf_SolveMove` 恒 -1（**无刀路上下文**
 *                    ⇒ 不适用；自带标记的 Move 也**不**据其自增）；
 *                    ③ **重解幂等**（同一刀路解两次 ⇒ 序列**逐位相同**）；
 *                    ④ **加字段不改变既有数值**（带标记与不带标记的**同一条**刀路
 *                    解出的 `tip`/`axis`/`joints`/状态/统计**逐位相同**）。
 *      2026-10-23  rev10 W254：**`RunMinTurnDpMultiCandidate` 新增「前驱判据」的可判别
 *                    实例**（并入**已登记**的 `Unit.IkBatchPathLongToolpathStackSafety`
 *                    ⇒ **零新增用例名**、**未改 `TestMain.cpp`**、**未新建测试文件**）。
 *                    背景：`src/IK/Inverse.cpp` rev19 把 MIN_TURN 分块 DP 的**前驱判据**
 *                    改成《09 篇》§6.2 的「**累计 ＋ 转移**取最小」（原按**局部步长**取
 *                    最小 ⇒ 与契约不等价 ⇒ 非全局最优）。
 *                    ① **原 40 点实例的期望值实测未变**（`turnTotal` 仍 228.00000000000031、
 *                       40/40 选补支）——理由：T-T 的**跨族步长恒 ≥ 同族步长** ⇒ 任何
 *                       「混族」路径都不可能优于「单一族」路径 ⇒ 该实例**结构上不可判别**；
 *                    ② 故**另加 2 点可判别实例**：第 1 点 (B,C)=(120,120) 两支候选都在
 *                       行程内、第 2 点 (B,C)=(90,30) 的补支 (−90,150) **超行程** ⇒ 该行
 *                       只有主支 ⇒ **真最优 300**（**独立穷举** 2² 组合核对）／**旧口径
 *                       360** ⇒ 差 60 度；新断言钉 `turnTotal` = 300 与逐点选支。
 *      2026-10-23  rev9  W252：**`RunMinTurnDpMultiCandidate` 的期望值与 DP 缺陷修复
 *                    同批更新**——`src/IK/Inverse.cpp` rev18 修好了 `XN_IK_MIN_TURN`
 *                    分块 DP 的「累计转角从未被最小化」缺陷（`dp`/`bt` 从第 2 行起
 *                    从不写入 ⇒ 恒选支 0）⇒ ⇒ 改前本组钉的 `turnTotal = 264` /
 *                    「DP 恒选主支」是**缺陷行为**的快照 ⇒ 现改为钉**转角最优**：
 *                    ① `turnTotal` = **228.00000000000031**（与独立 Viterbi 参考
 *                       实现**逐位相同**；改前 264.00000000000028）；
 *                    ② 逐位选支：**40/40 选补支**（改前 40/40 选主支）；
 *                    ③ 解的数值：旋转关节 ＝ 补支（`B − 180°` / `180° − C`，**由
 *                       FK 输入导出**），平移关节 ＝ 实测 (−10, −5, −3)；
 *                    ④ 步长/块缝连续性断言**不变**（步长量级与选支无关）。
 *                    **零新增用例名**、**未新建测试文件**、**未改 `TestMain.cpp`**。
 *      2026-10-23  rev8  W246：**MIN_TURN 分块 DP 的「多候选选优」**断言体
 *                    （`RunMinTurnDpMultiCandidate`，由
 *                    `Unit.IkBatchPathLongToolpathStackSafety` 调用）——
 *                    **未新增用例名**、**未新建测试文件**（`TestMain.cpp` 的用例
 *                    声明清单是全仓共享文件，不在本组路权内 ⇒ 同
 *                    `RunNonFiniteInputRejected` 的既有做法）：
 *                    ① **多候选构型**：T-T 五轴（双摆台，`XN_KIN_TABLE_TABLE`，旋轴
 *                       行程 ±120°）的**翻转象限**（B、C 同为约 60°..120°）⇒ 每刀位
 *                       枚举出 **2 支**候选（实测 40/40 点 `br.n == 2`）且**两支都落在
 *                       行程内** ⇒ 被淘汰的那支是**合法备选**，不是超限作废；
 *                    ② **DP 的选优结果**（逐位）：钉住每点**选中哪一支**、解的数值、
 *                       **块边界（31→32）处**的连续性（步长恒定、无跳变）；
 *                    ③ **确定性**：同输入连跑 3 次 ⇒ 明细与统计**逐位相同**；
 *                    ④ **失败语义**：`XN_OVERFLOW` 的「需求数」= **刀位数**（40），
 *                       失败**不改写**调用方出参（明细哨兵 / 统计哨兵 / 刀路不就地回填）。
 *                    ⚠️ 期望值取自**实测**（W246 探针 9）⇒ 其中「DP 恒选主支」是
 *                    **当前实测行为**，而**转角最优**应选补支（见 W246 报告「发现但
 *                    未修」一节）⇒ `src/` 修复后本组期望值必须同步更新。
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Core/Mem.h"
#include "XN/IK/IK.h"
#include "XN/IK/Inverse.h"
#include "XN/IK/PostXf.h"
#include "XN/IK/Singular.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"

#include <cmath>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

/* 前置声明（**定义在下方**，**文件作用域**——不在匿名命名空间内 ⇒ 声明必须与
 * 定义**同作用域**，否则会构成两个不同的同名函数而调用歧义）：批量刀路的
 * 构造器。`Unit.IkFkIkRoundTrip`（W155 的 A5）在其**定义之前**就要用。 */
void MakeReachablePose(XnHandle mach, int32_t i, XnVec3* tip, XnAxis* axis);
XnMove MakeFeedMove(XnVec3 pt, XnAxis axis);

namespace {

/// 往返容差（mm / 度）。依据：负责人实测基线 1.46e-14 mm / 0.000000°，
/// 此处放宽 5 个数量级以吸收平台差异，仍是浮点噪声量级。
constexpr double kTipTolMm = 1e-9;
constexpr double kAxisTolDeg = 1e-9;

/// 测试夹具：上下文 + 分区（分区即锁域，实体创建要求调用线程已绑定分区）。
struct XnTestPartition
{
    XnContext*   ctx = nullptr;  ///< 引擎上下文
    XnPartition* part = nullptr; ///< 分区
    int32_t      id = 0;         ///< 分区号
};

/// 建立夹具：创建上下文与分区，并把分区绑定到当前线程。
bool SetupPartition(XnTestPartition* f)
{
    if (XnContext_Create(nullptr, &f->ctx) != XN_OK) {
        return false;
    }
    if (XnStore_CreatePartition(f->ctx, &f->part) != XN_OK) {
        return false;
    }
    if (XnThread_PartitionId(f->part, &f->id) != XN_OK) {
        return false;
    }
    return XnThread_Bind(f->part) == XN_OK;
}

/// 拆夹具：解绑线程、销毁分区与上下文。
void TeardownPartition(XnTestPartition* f)
{
    XnThread_Unbind();
    if (f->part != nullptr) {
        XnStore_DestroyPartition(f->part);
        f->part = nullptr;
    }
    if (f->ctx != nullptr) {
        XnContext_Destroy(f->ctx);
        f->ctx = nullptr;
    }
}

/// 构造一个关节。
XnJoint MakeJoint(XnJointType type, double dx, double dy, double dz, double lo, double hi)
{
    XnJoint j;
    j.type = type;
    j.dir = XnVec3{ dx, dy, dz };
    j.origin = XnVec3{ 0.0, 0.0, 0.0 };
    j.minT = lo;
    j.maxT = hi;
    return j;
}

/// 构造标准刀尖参考系（z = +Z，x = +X）。
XnFrame BaseFrame()
{
    XnFrame f;
    f.origin = XnVec3{ 0.0, 0.0, 0.0 };
    f.z = XnVec3{ 0.0, 0.0, 1.0 };
    f.x = XnVec3{ 1.0, 0.0, 0.0 };
    f.y = XnVec3{ 0.0, 1.0, 0.0 };
    return f;
}

/// 点积。
double Dot(XnVec3 a, XnVec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/// 叉积。
XnVec3 Cross(XnVec3 a, XnVec3 b)
{
    return XnVec3{ a.y * b.z - a.z * b.y,
                   a.z * b.x - a.x * b.z,
                   a.x * b.y - a.y * b.x };
}

/// 两单位向量之间的夹角（度）。
/// @note 用 `atan2(|a×b|, a·b)` 而非 `acos(a·b)`：acos 在夹角趋近 0 时
///       丢失精度（导数发散），会把 1e-8 级的误差放大成 1e-4 级。
double AngleDeg(XnVec3 a, XnVec3 b)
{
    const double c = Dot(a, b);
    const XnVec3 cr = Cross(a, b);
    const double s = sqrt(cr.x * cr.x + cr.y * cr.y + cr.z * cr.z);
    return atan2(s, c) * 180.0 / 3.14159265358979323846;
}

/// 两点之间的距离（mm）。
double Dist(XnVec3 a, XnVec3 b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/// 构造合法的三轴机（三轴机是 IK 的解析基准：旋转步恒等，退化为线性解）。
XnMachineOpts ThreeAxisOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W27_3AXIS";
    o.chain.nJoints = 3;
    o.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin = XN_KIN_3AXIS;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    return o;
}

/// 构造合法的台台（T-T）五轴机：物理串联序 [旋1][旋2][X][Y][Z]。
/// @note 旋转轴**全在平移块之前**（`Machine.h` rev2 勘误：关节序列 = 物理
///       串联序；T-T 双摆台的旋转轴在 X/Y/Z **之下**）。
XnMachineOpts TableTableOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W27_TT_5AXIS";
    o.chain.nJoints = 5;
    o.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin = XN_KIN_TABLE_TABLE;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    return o;
}

/// 构造**卧式**（零位刀轴 = **+X**）的 T-T 五轴机：物理串联序 [旋1][旋2][X][Y][Z]。
///
/// @note 与 `TableTableOpts()` **同链**（同样的旋转轴 Y / X、同样的行程、同样的
///       工件系与刀尖系原点）⇒ 两台机器**只差零位刀轴** ⇒ 结果差异**可归因**。
/// @note 零位刀轴 = +X ⇒ 与 +Z 夹角 **90°** ⇒ 修前（D4）闭式核按「零位刀轴 = +Z」
///       解 ⇒ 姿态**恒偏 90°** ⇒ ④ 的 FK 往返校核（**真链**）把错姿态候选**全部
///       剔除** ⇒ 表现为「**全不可解**」（**假阴性**；错解进不了刀路 ⇒ 安全面无恙）。
/// @note 刀尖系的 `x` / `y` 取与 `z` 正交的一组（FK 只读 `toolFrame.origin` 与
///       `toolFrame.z`，但建机期校验帧的自洽 ⇒ 必须是正交单位组）。
XnMachineOpts HorizontalTableTableOpts()
{
    XnMachineOpts o = TableTableOpts();
    o.name = "W215_H_TT_5AXIS";
    o.chain.toolFrame.z = XnVec3{ 1.0, 0.0, 0.0 };
    o.chain.toolFrame.x = XnVec3{ 0.0, 1.0, 0.0 };
    o.chain.toolFrame.y = XnVec3{ 0.0, 0.0, 1.0 };
    return o;
}

/// 把**零位刀轴**转到 `+Z` 的**最小旋转**（与产品的 `PreRotationToZ` **同式同序**）。
///
/// @note 产品的构造（`src/IK/Inverse.cpp` 的 `PreRotationToZ`）：
///       `cr = t × +Z` → `s = |cr|` → `axis = cr/s` → `angle = atan2(s, t·+Z)`
///       → `MatRotAxis`。本函数**逐行照抄**（含 `cos`/`sin` 的调用次序）⇒ 两侧的
///       旋转矩阵**逐位相同** ⇒ 「分支等价性」的比对不会被末位差异污染。
/// @note `t` 须是**单位向量**（产品的 `t` 是归一化后的 `chain.toolFrame.z`）。
void PreRotationMatrix(const XnVec3& t, double m[9])
{
    const XnVec3 z{ 0.0, 0.0, 1.0 };
    const XnVec3 cr = Cross(t, z);
    const double s = sqrt(cr.x * cr.x + cr.y * cr.y + cr.z * cr.z);
    const double c = Dot(t, z);
    const XnVec3 axis{ cr.x / s, cr.y / s, cr.z / s };
    const double rad = atan2(s, c);
    const double cc = cos(rad);
    const double ss = sin(rad);
    const double tt = 1.0 - cc;
    const double x = axis.x;
    const double y = axis.y;
    const double zz = axis.z;
    m[0] = tt * x * x + cc;  m[1] = tt * x * y - ss * zz; m[2] = tt * x * zz + ss * y;
    m[3] = tt * x * y + ss * zz;  m[4] = tt * y * y + cc;  m[5] = tt * y * zz - ss * x;
    m[6] = tt * x * zz - ss * y;  m[7] = tt * y * zz + ss * x; m[8] = tt * zz * zz + cc;
}

/// 3×3 行主序矩阵 × 向量。
XnVec3 ApplyMat(const double m[9], const XnVec3& v)
{
    return XnVec3{ m[0] * v.x + m[1] * v.y + m[2] * v.z,
                   m[3] * v.x + m[4] * v.y + m[5] * v.z,
                   m[6] * v.x + m[7] * v.y + m[8] * v.z };
}

/// 把一份机床选项的**链**与**工件安装系**按 `m` 旋转（⇒ 整链刚体旋转的等价机）。
///
/// @note **工件系（`wcs.frame`）不转**：按 `Inverse.cpp` 的复合式
///       `V_machine = R_part · R_wcs · V_work`，`wcs.frame` 是工件系在**工件安装系**
///       里的表述（随工件走、**不随机床走**）⇒ 整链刚体旋转只该转 `partFrame`
///       ⇒ 复合变换恰为 `R` ⇒ 两台机器对**同一个工件系目标**解的是**同一个问题**。
XnMachineOpts RotatedMachineOpts(const XnMachineOpts& base, const double m[9])
{
    XnMachineOpts o = base;
    for (int32_t j = 0; j < o.chain.nJoints; ++j) {
        o.chain.joints[j].dir = ApplyMat(m, o.chain.joints[j].dir);
        o.chain.joints[j].origin = ApplyMat(m, o.chain.joints[j].origin);
    }
    o.chain.toolFrame.origin = ApplyMat(m, o.chain.toolFrame.origin);
    o.chain.toolFrame.z = ApplyMat(m, o.chain.toolFrame.z);
    o.chain.toolFrame.x = ApplyMat(m, o.chain.toolFrame.x);
    o.chain.toolFrame.y = ApplyMat(m, o.chain.toolFrame.y);
    o.chain.partFrame.origin = ApplyMat(m, o.chain.partFrame.origin);
    o.chain.partFrame.z = ApplyMat(m, o.chain.partFrame.z);
    o.chain.partFrame.x = ApplyMat(m, o.chain.partFrame.x);
    o.chain.partFrame.y = ApplyMat(m, o.chain.partFrame.y);
    return o;
}

/// 构造 **STRADDLE** 布局的 T-H（台转 + 头摆）机：物理串联序 [旋Y][X][Y][Z][旋X]。
///
/// @note 旋转轴**夹在平移块中间**（第一根在平移之前、第二根在平移之后）⇒ 每个
///       平移关节的「**下游旋转**」非平凡 ⇒ W192 的 D5（线性段双计下游旋转）
///       在这台机器上**必现**。
/// @note 旋转轴取 **Y、X**，与离屏探针 `build/wave/w184/probe.cpp` 的 `TH2`
///       **同构** ⇒ 两边的数字可比。
XnMachineOpts TableHeadStraddleOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W192_TH_STRADDLE";
    o.chain.nJoints = 5;
    o.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.joints[4] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    o.chain.kin = XN_KIN_TABLE_HEAD;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    return o;
}

/// 构造 **BACK** 布局的 H-H（双摆动主轴头）机：物理串联序 [X][Y][Z][旋Y][旋X]。
///
/// @note 旋转轴**全部排在平移块之后** ⇒ 每个平移关节的「下游旋转」= **全部**
///       旋转 ⇒ W192 的 D5 在这台机器上误差**最大**（离屏探针实测 4.747624082 mm）。
/// @note 与离屏探针的 `HH2` **同构** ⇒ 两边的数字可比。
XnMachineOpts HeadHeadBackOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W192_HH_BACK";
    o.chain.nJoints = 5;
    o.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.joints[3] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    o.chain.joints[4] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    o.chain.kin = XN_KIN_HEAD_HEAD;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    return o;
}

/// 构造 MIXED（**3 旋转关节**）机：物理串联序 [旋Y][旋X][旋Z][X][Y][Z]。
///
/// @note 三根旋转轴取 **Y、X、Z**（台摆 / 头摆 / 附加轴），与离屏探针
///       `build/wave/w184/probe.cpp` 的 MIXED3 **同构** ⇒ 两边的数字可比。
/// @note 旋转轴**全在平移块之前**（FRONT 布局）⇒ 线性段本身是对的
///       （跨布局的线性段缺陷属另一波次，不在此断言）。
XnMachineOpts MixedThreeRotaryOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W184_MIXED_3ROT";
    o.chain.nJoints = 6;
    o.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_ROTARY, 0.0, 0.0, 1.0, -120.0, 120.0);
    o.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[5] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin = XN_KIN_MIXED;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    return o;
}

/// 构造 MIXED（**3 旋转关节**）**卧式**机：零位刀轴 = **+X**（台摆 Y / 头摆 X /
///       附加 Z），旋转行程 ±120°、平移 ±500 mm。
///
/// @note 与离屏探针 `build/wave/w230/w230_probe.cpp` 的 MIXED3 **卧式**机
///       **逐字段同构**（`toolFrame` ＝ z:+X / x:+Y / y:+Z；`partFrame` 与
///       `wcs.frame` ＝ 标准 +Z 帧；平移关节全 ±500 mm）⇒ 探针实测值可直接作
///       本断言的期望值。
/// @note **零位刀轴 ≠ +Z** ⇒ 求解期走 **D4 预旋转**路径（W215）⇒ MIXED 闭式核的
///       规范形式在这台机上**不成立** ⇒ 冗余维（`q2`）的候选生成缺陷**只在这台
///       机上暴露**（立式机的冗余轴退化，见 W230 报告 §5）。
XnMachineOpts MixedThreeRotaryHorizontalOpts()
{
    XnMachineOpts o = MixedThreeRotaryOpts();
    o.name = "W230_MIXED_3ROT_H";
    o.chain.toolFrame.origin = XnVec3{ 0.0, 0.0, 0.0 };
    o.chain.toolFrame.z = XnVec3{ 1.0, 0.0, 0.0 };
    o.chain.toolFrame.x = XnVec3{ 0.0, 1.0, 0.0 };
    o.chain.toolFrame.y = XnVec3{ 0.0, 0.0, 1.0 };
    o.wcs.frame = BaseFrame();
    o.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -500.0, 500.0);
    o.chain.joints[5] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -500.0, 500.0);
    return o;
}

/// 构造默认 IK 选项（工件系留零 ⇒ 取机床默认工件坐标系）。
XnIkOpts BaseIkOpts()
{
    XnIkOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnIkOpts));
    o.mode = XN_IK_NEAREST;
    o.lockAxis = -1;
    o.work = XnFrame{};
    o.nPrev = 0;       // 长度不符 ⇒ prev 全 0（首刀位）
    o.tolDeg = 0.0;    // <= 0 ⇒ 用默认 0.01
    return o;
}

/// W192（D5）的**直接**判据：公开 `XnIk_LinSolve` 解出平移 ⇒ 按**链内顺序**装配
/// 关节角 ⇒ 交给**公开 FK** `XnIk_Forward` ⇒ 看 FK 复现的刀尖与目标差多少。
///
/// @param mach 机床句柄。
/// @param nRot 链内旋转关节数（`rotAngle[]` 按链序填）。
/// @param target 目标刀尖（机床系，mm）。
/// @return FK 复现刀尖与目标的距离（mm）；**-1 表示调用链自身失败**（不可解）。
/// @note 这是**与布局无关**的判决：线性解与 FK 不自洽 ⇒ 位置误差大。
/// @note 旋转角固定取 **30° / 20°**（与离屏探针 `build/wave/w184/probe.cpp` 的
///       G8 组**同值** ⇒ 两边的数字可直接对照）。
double LinSolveFkRoundTrip(XnHandle mach, int32_t nRot, const XnVec3& target)
{
    XnMachine mi;
    memset(&mi, 0, sizeof(mi));
    if (XnMachine_Ask(mach, &mi) != XN_OK) {
        return -1.0;
    }
    XnIkLinCtx lc;
    memset(&lc, 0, sizeof(lc));
    lc.structSize = static_cast<int32_t>(sizeof(XnIkLinCtx));
    lc.nLin = 3;
    lc.nRot = nRot;
    lc.pad0 = 0;
    lc.chain = &mi.chain;
    lc.rotAngle[0] = 30.0;          // 链内**第一**根旋转轴
    lc.rotAngle[1] = 20.0;          // 链内**第二**根旋转轴
    lc.rotAngle[2] = 0.0;
    lc.target = target;
    if (XnIk_LinSolve(&lc) != XN_OK) {
        return -1.0;
    }
    /* 按**链内顺序**装配：旋转取 `rotAngle[链序]`、平移取 `value[链序]`。 */
    double joints[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    int32_t ro = 0;
    int32_t lo = 0;
    for (int32_t j = 0; j < mi.chain.nJoints; ++j) {
        if (mi.chain.joints[j].type == XN_JOINT_LINEAR) {
            joints[j] = lc.value[lo];
            ++lo;
        } else {
            joints[j] = lc.rotAngle[ro];
            ++ro;
        }
    }
    XnVec3 tip;
    XnAxis axis;
    if (XnIk_Forward(mach, joints, mi.chain.nJoints, &tip, &axis) != XN_OK) {
        return -1.0;
    }
    return Dist(tip, target);
}

/// D-88 非有限浮点入参矩阵的断言体（由 `Unit.IkFailureContract` 调用）。
///
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
/// @note 独立成函数而非独立用例：`tests/Framework/TestMain.cpp` 的**用例声明
///       清单**是全仓共享文件（W49 / W50 同在改），新增用例须改它 ⇒ 会与在飞
///       组员撞写。本组**不跨组改文件**，故把断言并入已登记的失败契约用例。
void RunNonFiniteInputRejected(XnTestPartition& fx);

/// W205（D-ω1 ＋ D-ω2）：增量路径**旋转步**的断言体（由 `Unit.IkFkIkRoundTrip` 调用）。
///
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
/// @note 独立成函数而非独立用例：理由同 `RunNonFiniteInputRejected`（用例声明清单
///       是全仓共享文件 ⇒ 本组**不新增用例名**、**不新建测试文件**）。
void RunIncrementalRotationStep(XnTestPartition& fx);

/// W205（D-ω3）：增量路径**关节行程**的断言体（由 `Unit.IkFailureContract` 调用）。
///
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
/// @note 独立成函数而非独立用例：理由同 `RunNonFiniteInputRejected`。
void RunIncrementalTravelLimit(XnTestPartition& fx);

/// W215（D-4）：**零位刀轴预旋转**的断言体（由 `Unit.IkFkIkRoundTrip` 调用）。
///
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
/// @note 独立成函数而非独立用例：理由同 `RunNonFiniteInputRejected`（用例声明清单
///       是全仓共享文件 ⇒ 本组**不新增用例名**、**不新建测试文件**）。
void RunPreRotationZeroToolAxis(XnTestPartition& fx);

/// W246：**MIN_TURN 分块 DP 的「多候选选优」**断言体（由
/// `Unit.IkBatchPathLongToolpathStackSafety` 调用）。
///
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
/// @note 独立成函数而非独立用例：理由同 `RunNonFiniteInputRejected`（用例声明清单
///       是全仓共享文件 ⇒ 本组**不新增用例名**、**不新建测试文件**）。
/// @note ★ **W252**：钉的是**转角最优**（DP 真正最小化累计转角后的行为）——修好
///       `src/IK/Inverse.cpp` 的分块 DP 后，多候选下 DP **逐位选补支**（不再恒选
///       主支）⇒ 本组期望值已与该修复**同批**更新（见 `src/IK/Inverse.cpp` rev18
///       与本文件 rev9）。
void RunMinTurnDpMultiCandidate(XnTestPartition& fx);

/// W3ik：**批量 IK 公开门面 `XnIk_SolvePath`** 的**成功路径**契约断言体
/// （由 `Unit.IkBatchPathLongToolpathStackSafety` 调用）。
///
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
/// @note 独立成函数而非独立用例：理由同 `RunNonFiniteInputRejected`（用例声明清单
///       是全仓共享文件 ⇒ 本组**不新增用例名**、**不新建测试文件**）。
/// @note **为什么现在补**：G6 的 K-01 套件本轮起改测**批量入口**
///       `XnIk_SolvePath` ⇒ 该路径**首次被门禁度量** ⇒ 必须「先正确、后快」。
void RunSolvePathFacadeContract(XnTestPartition& fx);

/// W3ik：**批量 IK 公开门面 `XnIk_SolvePath`** 的**失败契约 / 前置条件**断言体
/// （由 `Unit.IkFailureContract` 调用）。
///
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
/// @note 独立成函数而非独立用例：理由同 `RunNonFiniteInputRejected`。
void RunSolvePathFacadeFailureContract(XnTestPartition& fx);

/// 构造带**非零 β 与 G54 偏置**的 T-T 机床选项（与 `TableTableOpts()` **同链、
/// 同姿态**：`wcs.frame` 留零 ⇒ 建机时归一为机床系 ⇒ 唯一变量是工件系的
/// **数值量**：β 与 G54 偏置）。
///
/// @note 参数化取值（而非写死）⇒ 对照组（β=0、偏置全 0）由**同一个**构造器
///       产出 ⇒ 两台机床**只差**这几个数 ⇒ 结果差异**可归因**。
/// @note β=30°、偏置=(12, −7, 3) mm ⇒ 三个偏置分量**都非零** ⇒ 覆盖
///       `shift[0]` / `shift[1]` / `shift[2]` 三条丢弃路径。
XnMachineOpts TableTableOptsWithWcsNumbers(double rotary, double shift0,
                                            double shift1, double shift2)
{
    XnMachineOpts o = TableTableOpts();
    o.wcs.rotary = rotary;
    o.wcs.shift[0] = shift0;
    o.wcs.shift[1] = shift1;
    o.wcs.shift[2] = shift2;
    return o;
}

/// 诊断读回快照（`src/Core/Diag.cpp` 的**进程级**环形缓冲）。
struct DiagSnapshot
{
    int32_t total = 0;   ///< 读回的记录总数
    int32_t warn = 0;    ///< 其中 `XN_DIAG_WARN` 的条数
    int32_t warnOk = 0;  ///< 其中 `XN_DIAG_WARN` **且** `status == XN_OK` 的条数
    int32_t other = 0;   ///< 其它级别的条数（噪声）
};

/// 读回当前诊断缓冲并汇总（**不清空**：清空由调用方在触发**前**做）。
///
/// @note 诊断缓冲是**进程级**的 ⇒ 每组断言必须在触发**前** `XnDiag_Clear()`
///       （与 `tests/Unit/TestPost.cpp` 的 `CountDiagWarn` 同一手法）⇒ 数到的
///       **只**是本组自己触发的记录。
/// @note `XnDiag_Read` 的 `n` 是**缓冲内的可用条数**（不是本次送达条数）⇒
///       实际送达条数取 `min(n, cap)`。
DiagSnapshot ReadDiagSnapshot()
{
    XnDiagRecord buf[64];
    memset(buf, 0, sizeof(buf));
    int32_t n = 0;
    int32_t dropped = 0;
    DiagSnapshot s;
    const XnStatus st = XnDiag_Read(buf, 64, &n, &dropped);
    if (st != XN_OK && st != XN_OVERFLOW) {
        return s;                              // 读失败 ⇒ 全 0（断言会转红）
    }
    const int32_t avail = (n < 64) ? n : 64;
    s.total = avail;
    for (int32_t i = 0; i < avail; ++i) {
        if (buf[i].level == XN_DIAG_WARN) {
            ++s.warn;
            if (buf[i].status == XN_OK) {
                ++s.warnOk;
            }
        } else {
            ++s.other;
        }
    }
    return s;
}

} // namespace

// ── 三轴机：解析基准（FK 是恒等映射，IK 退化为线性解）────────────────────
XN_TEST(Unit, IkThreeAxisAnalytic)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts m = ThreeAxisOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnIkOpts opts = BaseIkOpts();
    XnIkResult res;
    memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkResult));

    /* **解析对照**：三轴机无旋转关节 ⇒ FK 退化为 (qx, qy, qz) 与刀轴 +Z。
     * 往返：FK → IK → FK 必须逐项还原。 */
    const double q[3] = { 10.0, -20.0, 30.0 };
    XnVec3 tip;
    XnAxis axis;
    XN_CHECK_STATUS(XnIk_Forward(mach, q, 3, &tip, &axis));
    XN_CHECK_NEAR(tip.x, 10.0, 1e-12, "解析：三轴机 FK 的 x = 关节角 x");
    XN_CHECK_NEAR(tip.y, -20.0, 1e-12, "解析：三轴机 FK 的 y = 关节角 y");
    XN_CHECK_NEAR(tip.z, 30.0, 1e-12, "解析：三轴机 FK 的 z = 关节角 z");
    XN_CHECK_NEAR(axis.x, 0.0, 1e-15, "解析：三轴机零位刀轴 = +Z");
    XN_CHECK_NEAR(axis.y, 0.0, 1e-15, "解析：三轴机零位刀轴 = +Z");
    XN_CHECK_NEAR(axis.z, 1.0, 1e-15, "解析：三轴机零位刀轴 = +Z");

    XN_CHECK_STATUS(XnIk_Solve(mach, &tip, &axis, &opts, &res));
    XN_CHECK_EQ(res.nJoints, 3);
    XN_CHECK_EQ(static_cast<long long>(res.status), static_cast<long long>(XN_IK_OK));
    XN_CHECK_NEAR(res.joints[0], 10.0, 1e-9, "解析：IK 还原 X 关节角");
    XN_CHECK_NEAR(res.joints[1], -20.0, 1e-9, "解析：IK 还原 Y 关节角");
    XN_CHECK_NEAR(res.joints[2], 30.0, 1e-9, "解析：IK 还原 Z 关节角");
    XN_CHECK_NEAR(res.axisErr, 0.0, 1e-9, "解析：刀轴误差为 0（退化到恒等映射）");

    /* 三轴机的刀轴是**机床属性**：目标刀轴与链零位刀轴不匹配 ⇒ 无解
     * （ADR-5）。防的回归：三轴机"解出"一个歪刀轴 ⇒ 刀路带着一个机床做不到
     * 的姿态下发到机床。 */
    const XnAxis tilted = XnVec3{ 1.0, 0.0, 0.0 };
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tip, &tilted, &opts, &res), XN_MACH_LIMIT);

    TeardownPartition(&fx);
}

// ── T-T 五轴机：FK∘IK 往返（负责人实测基线 1.46e-14 mm / 0.000000°）──────
XN_TEST(Unit, IkFkIkRoundTrip)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts m = TableTableOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnIkOpts opts = BaseIkOpts();
    XnIkResult res;
    memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkResult));

    /* 6 组关节角：全零、大小角度混合、含负值、含非 +Z 的斜刀轴。
     * 期望值**不手工编造**——由 FK 生成，故"两次 FK 必相等"是被测的恒等式。 */
    const double cases[6][5] = {
        {   0.0,    0.0,    0.0,   0.0,   0.0 },
        {  10.0,   15.0,  100.0, 200.0, -50.0 },
        { -25.0,   30.0,  -80.0,  40.0, 120.0 },
        {   5.0,  -40.0,    0.0,   0.0,   0.0 },
        {  35.0,  -20.0,  250.0, -150.0,  75.0 },
        { -10.0,   45.0,  -20.0,  10.0, -30.0 }
    };

    for (int i = 0; i < 6; ++i) {
        const double* q = cases[i];

        /* ① 正运动学：由关节角生成刀位。 */
        XnVec3 tip;
        XnAxis axis;
        XN_CHECK_STATUS(XnIk_Forward(mach, q, 5, &tip, &axis));

        /* ② 逆运动学：从刀位解回关节角。 */
        memset(&res, 0, sizeof(res));
        res.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XN_CHECK_STATUS(XnIk_Solve(mach, &tip, &axis, &opts, &res));
        XN_CHECK_EQ(res.nJoints, 5);
        XN_CHECK_TRUE(res.axisErr <= 1e-9);

        /* ③ 把解出的角度代回正运动学 ⇒ 必须还原原刀位。 */
        XnVec3 tip2;
        XnAxis axis2;
        XN_CHECK_STATUS(XnIk_Forward(mach, res.joints, 5, &tip2, &axis2));

        const double tipErr = Dist(tip, tip2);
        const double axisErr = AngleDeg(axis, axis2);
        XN_CHECK_NEAR(tipErr, 0.0, kTipTolMm,
                      "解析：FK(IK(FK(q))) 的刀尖偏差为 0（基线 1.46e-14 mm）");
        XN_CHECK_NEAR(axisErr, 0.0, kAxisTolDeg,
                      "解析：FK(IK(FK(q))) 的刀轴偏差为 0（基线 0.000000°）");
    }

    /* **同一刀位求解两次 ⇒ 逐位相同**（P6 确定性：同输入 ⇒ 同输出）。
     * 防的回归：解算过程中用了无序容器/哈希序 ⇒ 同一刀位两次出不同的 A/B/C，
     * 刀路在机床上来回跳动（"抖动"是五轴最典型的现场故障）。 */
    XnVec3 tip;
    XnAxis axis;
    const double q[5] = { 12.0, 18.0, 60.0, 30.0, -20.0 };
    XN_CHECK_STATUS(XnIk_Forward(mach, q, 5, &tip, &axis));

    XnIkResult r1;
    memset(&r1, 0, sizeof(r1));
    r1.structSize = static_cast<int32_t>(sizeof(XnIkResult));
    XN_CHECK_STATUS(XnIk_Solve(mach, &tip, &axis, &opts, &r1));
    XnIkResult r2;
    memset(&r2, 0, sizeof(r2));
    r2.structSize = static_cast<int32_t>(sizeof(XnIkResult));
    XN_CHECK_STATUS(XnIk_Solve(mach, &tip, &axis, &opts, &r2));
    for (int j = 0; j < 5; ++j) {
        XN_CHECK_NEAR(r2.joints[j], r1.joints[j], 0.0,
                      "P6：同输入两次求解的关节角逐位相同");
    }
    XN_CHECK_NEAR(r2.axisErr, r1.axisErr, 0.0, "P6：同输入两次求解的误差逐位相同");

    /* ══════════════════════════════════════════════════════════════════════
     * W155：调用方工件系**整体取代**机床工件系 ⇒ 机床的 β 与 G54 偏置被
     * **丢弃**（**不叠加**）——**可观测化**（诊断 + 断言）。
     *
     * **判据**（`src/IK/Inverse.cpp` 的 `EffectiveWcs`，**逐字沿用**取代判据）：
     *   ① `opts != nullptr` 且 `LenSq(opts->work.z) > kTiny`（"调用方给了工件系"）
     *      **且**
     *   ② 机床侧存在**被丢弃的非零数值量**：`mach.wcs.rotary != 0` **或**
     *      `mach.wcs.shift[0..2]` 有任一分量 `!= 0`。
     *   级别 `XN_DIAG_WARN`、状态码 `XN_OK` ⇒ **执行成功并告警**，**不是错误码**
     *   ⇒ 求解仍 `XN_OK`（铁律：检出问题 ≠ 执行失败）。
     *
     * **口径**：机床工件系的**姿态**（`wcs.frame`）被替换**始终发生**，但那是
     * **替换**、不是**丢弃** ⇒ 诊断针对的是**数值量**的丢失（β 与 G54 偏置）。
     *
     * ⚠️ **既有断言一条未动**：本块是**纯追加**（前面所有断言原样保留）。
     * ══════════════════════════════════════════════════════════════════════ */
    {
        /* 目标刀位：由 FK 从**已知关节角**生成（期望值**不手工编造** ⇒ 期望
         * 来自正运动学本身，无外部权威解）。 */
        const double qw[5] = { 11.0, 19.0, 55.0, 28.0, -17.0 };
        XnVec3 tipW;
        XnAxis axisW;

        /* ── A1：机床 β≠0 + 偏置≠0 + 调用方 `work.z` 非零 ⇒ **恰好 1 条**
         * WARN 诊断（状态码 `XN_OK`），**求解仍 `XN_OK`**。 ── */
        XnMachineOpts mBeta = TableTableOptsWithWcsNumbers(30.0, 12.0, -7.0, 3.0);
        XnHandle machBeta = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &mBeta, &machBeta));
        XN_CHECK_STATUS(XnIk_Forward(machBeta, qw, 5, &tipW, &axisW));

        XnIkOpts optsWork = BaseIkOpts();
        optsWork.work = BaseFrame();             // 调用方给了工件系（z 非零 ⇒ 取代）

        XnDiag_Clear();
        XnIkResult resBeta;
        memset(&resBeta, 0, sizeof(resBeta));
        resBeta.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XN_CHECK_STATUS(XnIk_Solve(machBeta, &tipW, &axisW, &optsWork, &resBeta));
        const DiagSnapshot dsA1 = ReadDiagSnapshot();
        XN_CHECK_EQ(dsA1.total, 1);              // A1：缓冲里恰好 1 条
        XN_CHECK_EQ(dsA1.warn, 1);               // A1：恰好 1 条 XN_DIAG_WARN
        XN_CHECK_EQ(dsA1.warnOk, 1);             // A1：状态码 == XN_OK（不是错误码）
        XN_CHECK_EQ(dsA1.other, 0);              // A1：无其它级别的记录

        /* ── A2（对照组）：机床 β=0 + 偏置全 0 ⇒ **0 条**（没有东西被丢弃 ⇒
         * 不制造噪声）。 ── */
        XnMachineOpts mZero = TableTableOptsWithWcsNumbers(0.0, 0.0, 0.0, 0.0);
        XnHandle machZero = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &mZero, &machZero));

        XnDiag_Clear();
        XnIkResult resZero;
        memset(&resZero, 0, sizeof(resZero));
        resZero.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XN_CHECK_STATUS(XnIk_Solve(machZero, &tipW, &axisW, &optsWork, &resZero));
        const DiagSnapshot dsA2 = ReadDiagSnapshot();
        XN_CHECK_EQ(dsA2.total, 0);              // A2：0 条诊断

        /* ── A3：调用方 `work.z` 为**零向量**（= "未给" ⇒ **不取代** ⇒ 没有
         * 丢弃）⇒ **0 条**诊断。 ── */
        XnIkOpts optsNoWork = BaseIkOpts();      // work = XnFrame{} ⇒ z 是零向量
        const double workZSq = optsNoWork.work.z.x * optsNoWork.work.z.x +
                               optsNoWork.work.z.y * optsNoWork.work.z.y +
                               optsNoWork.work.z.z * optsNoWork.work.z.z;
        XN_CHECK_TRUE(workZSq <= 1e-12);         // 前提：work.z 零向量 ⇒ "未给"

        XnDiag_Clear();
        XnIkResult resNoWork;
        memset(&resNoWork, 0, sizeof(resNoWork));
        resNoWork.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XN_CHECK_STATUS(XnIk_Solve(machBeta, &tipW, &axisW, &optsNoWork, &resNoWork));
        const DiagSnapshot dsA3 = ReadDiagSnapshot();
        XN_CHECK_EQ(dsA3.total, 0);              // A3：0 条诊断（未取代 ⇒ 未丢弃）

        /* A3 的**对照**：机床 β=30 **且未取代** ⇒ β **真的**参与求解 ⇒ 结果
         * **必须**与 β=0 机床（A2）**不同**。这条是 A4 的"牙齿"：它证明 β 在
         * 本机床上**确实有影响** ⇒ 于是 A4 的"逐位相同"只能解释为"β 被丢弃"。 */
        XN_CHECK_TRUE(memcmp(resNoWork.joints, resZero.joints,
                             sizeof(double) * 5) != 0);

        /* ── A4：β 与 G54 偏置**被丢弃** ⇒ 机床的 β / 偏置**不进入**结果 ──
         * 同一条刀位、同一份调用方工件系：机床（β=30、偏置≠0）与机床（β=0、
         * 偏置全 0）两台 ⇒ **旋转关节角（A/B）逐位相同**。若 β / 偏置被应用
         * ⇒ 两组结果必不同（W154 实测：程序 A/B 相差 8.108° / 7.320°）。 */
        XN_CHECK_TRUE(memcmp(resBeta.joints, resZero.joints,
                             sizeof(double) * 5) == 0);

        /* ── A5：批量路径 ⇒ 诊断**恰好 1 条**（不是 N 条）──
         * `SolvePathCore` 每批**只调一次** `EffectiveWcs` ⇒ 整条刀路只应
         * 产生 1 条诊断。刀位由 FK 反推 ⇒ **可达**（非手工编造坐标）。 */
        XnArena* arena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
        XN_REQUIRE_TRUE(arena != nullptr);
        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
        XN_REQUIRE_TRUE(tp != nullptr);
        const int32_t nMoves = 5;                 // N ≥ 3（规格要求）
        XN_CHECK_STATUS(XnToolpath_Reserve(tp, nMoves));
        for (int32_t i = 0; i < nMoves; ++i) {
            XnVec3 tip;
            XnAxis axis;
            MakeReachablePose(machBeta, i, &tip, &axis);
            const XnMove mv = MakeFeedMove(tip, axis);
            XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));
        }
        XN_CHECK_EQ(XnToolpath_Count(tp), nMoves);

        XnIkOpts optsBatch = BaseIkOpts();
        optsBatch.work = BaseFrame();             // 调用方给了工件系（⇒ 会取代）

        XnDiag_Clear();
        int32_t nOk = 0;
        int32_t nBad = 0;
        int32_t nLocked = 0;
        XN_CHECK_STATUS(XnIk_SolvePath(machBeta, tp, &optsBatch, &nOk, &nBad, &nLocked));
        const DiagSnapshot dsA5 = ReadDiagSnapshot();
        XN_CHECK_EQ(dsA5.total, 1);              // A5：整批恰好 1 条（不是 N 条）
        XN_CHECK_EQ(dsA5.warn, 1);               // A5：恰好 1 条 XN_DIAG_WARN
        XN_CHECK_EQ(dsA5.warnOk, 1);             // A5：状态码 == XN_OK
        XN_CHECK_EQ(nOk, nMoves);                 // A5：批量解算仍成功（不是失败）
        XN_CHECK_EQ(nBad, 0);
        XN_CHECK_EQ(nLocked, 0);

        XnArena_Destroy(arena);
    }

    /* ══════════════════════════════════════════════════════════════════════
     * W184：MIXED（3 旋转关节）旋转解的**三处缺陷**修好后的回归断言。
     *
     * ① **D1 单位混用**：改前 `theta = atan2(...)` 是**弧度**，却被写进**度制**
     *    的 `q[]`（FK 用 `DegToRad(q)` 消费）⇒ 关节角小了 57.2958 倍 ⇒ 可解
     *    倾角被压到 `tolDeg / 0.982547`（默认 0.01° ⇒ **≤ 0.0102°**）⇒
     *    61 个网格点只解出 4 个（且**连零倾斜都解不出**）。
     * ② **D2 量纲错配**：`:649` 把**绝对量**换成**增量**、`:652` 减的却是
     *    **增量** ⇒ 同轴重复时 `theta` 反而变大 ⇒ 必败。
     * ③ **D3 退化误判**：`V0 ∥ V` 直接判无解 ⇒ **目标刀轴 = +Z 也解不出**。
     *
     * 断言口径（**公开 API**，与离屏探针 `build/wave/w184/probe.cpp` 同一
     * 参数化 ⇒ 两边数字可比）：目标刀轴 `v = (sin t·sin φ, −sin t·cos φ, cos t)`
     * （t = 倾角、φ = 残余轴方位角）。
     *   · **零倾斜**（+Z）必须解出，且三根旋转轴**全 0**（D3 的牙齿）。
     *   · 倾 10°、绕 **+X** ⇒ 第二根旋转关节角必须是 **10.0 度**（D1 的牙齿：
     *     改前给的是 0.174533 = 10° 的**弧度**值 ⇒ 这条断言改前必红）。
     *   · 倾 0.1°…45°、倾 30° × 8 方位 ⇒ **全部**解出（D2 的覆盖面）。
     *   · 每个解都过**独立** FK 校核（`XnIk_VerifyFk`）⇒ 不给错姿态。
     * ══════════════════════════════════════════════════════════════════════ */
    {
        XnMachineOpts mo = MixedThreeRotaryOpts();
        XnHandle mmach = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &mo, &mmach));

        const double kW184Deg = 3.14159265358979323846 / 180.0;
        struct Pose { double tilt; double phi; };
        /* 倾 90° × 方位 0° / 180° **不在此列**：那是**双奇异**位姿（刀轴与台摆
         * 轴共线 ⇒ 台摆轴与主轴**双双**锁死 ⇒ 机器既有策略报
         * `XN_MACH_AXIS_LOCK`）⇒ 不是"解不出"，是"禁止运动"（见 W184 报告）。 */
        const Pose poses[] = {
            { 0.1, 0.0 }, { 0.1, 90.0 }, { 1.0, 0.0 }, { 1.0, 90.0 },
            { 10.0, 0.0 }, { 10.0, 90.0 }, { 30.0, 0.0 }, { 30.0, 45.0 },
            { 30.0, 90.0 }, { 30.0, 135.0 }, { 30.0, 180.0 }, { 30.0, 225.0 },
            { 30.0, 270.0 }, { 30.0, 315.0 }, { 45.0, 0.0 }, { 45.0, 90.0 },
            { 90.0, 90.0 }
        };
        const int32_t nPose = static_cast<int32_t>(sizeof(poses) / sizeof(poses[0]));
        const XnVec3 tipM{ 10.0, 0.0, -5.0 };
        for (int32_t i = 0; i < nPose; ++i) {
            const double t = poses[i].tilt * kW184Deg;
            const double p = poses[i].phi * kW184Deg;
            const XnAxis ax{ std::sin(t) * std::sin(p), -std::sin(t) * std::cos(p),
                             std::cos(t) };
            XnIkResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnIkResult));
            XN_CHECK_STATUS(XnIk_Solve(mmach, &tipM, &ax, &opts, &r));
            XN_CHECK_TRUE(r.axisErr <= 0.01);
            /* 独立 FK 校核（**不信任**本层自报的 `axisErr`） */
            XnIkVerify vf;
            memset(&vf, 0, sizeof(vf));
            vf.structSize = static_cast<int32_t>(sizeof(XnIkVerify));
            vf.nJoints = 6;
            vf.tip = tipM;
            vf.axis = ax;
            for (int32_t j = 0; j < 6; ++j) {
                vf.joints[j] = r.joints[j];
            }
            XN_CHECK_STATUS(XnIk_VerifyFk(mmach, &vf));
            XN_CHECK_TRUE(vf.axisErr <= 0.01);
        }

        /* D1 的"牙齿"：倾 10°、绕 **+X** ⇒ 目标刀轴 = R(X, 10°)·+Z ⇒ 解必须是
         * **第二根旋转关节 = 10.0 度**（度制）。改前写进去的是弧度 0.174533
         * ⇒ 这条断言在改前**必红**（差 57.2958 倍）。 */
        {
            const double t = 10.0 * kW184Deg;
            const XnAxis ax{ 0.0, -std::sin(t), std::cos(t) };
            XnIkResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnIkResult));
            XN_CHECK_STATUS(XnIk_Solve(mmach, &tipM, &ax, &opts, &r));
            XN_CHECK_NEAR(r.joints[1], 10.0, 1e-9,
                          "W184 D1：关节角在**度制**（改前给的是弧度 0.174533）");
            XN_CHECK_NEAR(r.joints[0], 0.0, 1e-9, "W184：台摆轴角为 0");
            XN_CHECK_NEAR(r.joints[2], 0.0, 1e-9,
                          "W184：附加轴角为 0（冗余参数取零位 ⇒ 解离零位最近）");
        }

        /* D3 的"牙齿"：零倾斜（目标刀轴 = +Z）⇒ **零位候选** ⇒ 三根旋转轴全 0。 */
        {
            const XnAxis ax{ 0.0, 0.0, 1.0 };
            XnIkResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnIkResult));
            XN_CHECK_STATUS(XnIk_Solve(mmach, &tipM, &ax, &opts, &r));
            for (int32_t j = 0; j < 3; ++j) {
                XN_CHECK_NEAR(r.joints[j], 0.0, 1e-12,
                              "W184 D3：零倾斜 ⇒ 零位候选（三根旋转轴全 0）");
            }
        }
    }

    /* ══════════════════════════════════════════════════════════════════════
     * W230：MIXED（3 旋转关节）**卧式**机 —— 能力面 ＋ 零回归 ＋ 确定性 ＋ 契约。
     *
     * **缺陷（能力面）**：MIXED 的冗余参数 `q2` 的候选集只有 `{0}` ∪ 4 个**可行弧
     * 端点**；端点处两轴子链恰在**可达边界**（`λ → 0` ⇒ 肘部伸直 ⇒ `|q1| → 180°`）
     * ⇒ **健康解所在的弧内部从未被采样** ⇒ 几何可达的姿态被判「超限」：卧式 MIXED3
     * （零位刀轴 +X、旋转 Y/X/Z、行程 ±120°）的 56 个目标网格里 **24** 个报
     * `XN_MACH_LIMIT`（修前实测），而它们在**连续** `q2` 上都有**库内 FK 复核**
     * 通过的解 ⇒ 缺口在**候选生成器**，不在机床能力。
     *
     * **修法**：主候选（选法一字未改）**有效**时直接采用 ⇒ 已解出的目标**逐位
     * 不变**；**无效**时按**固定次序**遍历**可行弧内部采样点**（＋主候选没用上的
     * 其余 `q2` 候选），取第一个过完「限位校核 + FK 往返校核」者 ⇒ **仍只产出 1
     * 个候选**（公共头 `include/XN/IK/Inverse.h:334` 不动 ⇒ **零 ABI**）。
     *
     * **断言口径**（**公开 API**）：
     *   ① **能力**：56 个目标**全部** `XN_OK`（修前只有 32 个）—— 期望表里标「本波」
     *      的 **24** 行即修前报 `XN_MACH_LIMIT` 的那批；
     *   ② **零回归**：修前已解出的 **32** 个目标，三个旋转关节角**不变**——期望表
     *      里标「基线」的行 ＝ **修前库（HEAD）实测值**（离屏探针
     *      `build/wave/w230/probe_base.out`），容差 1e-9 度（同本文件既有约定）；
     *   ③ **公开保证**：每个解都过**库内**限位校核（`XnMachine_CheckJoint`）与
     *      **独立** FK 往返校核（`XnIk_VerifyFk`）；
     *   ④ **确定性**（P6）：同一输入两次解 ⇒ `joints` **逐位相同**（memcmp）；
     *   ⑤ **契约**：旋转核 `XnIk_RotMixed` 的 `out->n` **恒为 1**（一目标一候选）。
     * ══════════════════════════════════════════════════════════════════════ */
    {
        XnMachineOpts mo = MixedThreeRotaryHorizontalOpts();
        XnHandle mmach = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &mo, &mmach));

        struct Exp { double tilt; double az; double q0; double q1; double q2; };
        /* 期望值：**修前库（HEAD）** 实测的 32 个（标「基线」）＋ **修后库** 实测的
         * 24 个（标「本波」）；单位 ＝ 度；容差 1e-9（与本文件既有约定一致）。 */
        static const Exp kExp[56] = {
            // { 倾角, 方位, q0, q1, q2 }   —— 期望值（度）
            // 「基线」＝ 修前库（HEAD）实测；「本波」＝ 修后库实测
            {   0.0,   0.0,  -90.000000000,    0.000000000,    0.000000000 },  // 基线 余量 30.0000
            {   0.0,  45.0,  -90.000000000,    0.000000000,    0.000000000 },  // 基线 余量 30.0000
            {   0.0,  90.0,  -90.000000000,    0.000000000,    0.000000000 },  // 基线 余量 30.0000
            {   0.0, 135.0,  -90.000000000,    0.000000000,    0.000000000 },  // 基线 余量 30.0000
            {   0.0, 180.0,  -90.000000000,    0.000000000,    0.000000000 },  // 基线 余量 30.0000
            {   0.0, 225.0,  -90.000000000,    0.000000000,    0.000000000 },  // 基线 余量 30.0000
            {   0.0, 270.0,  -90.000000000,    0.000000000,    0.000000000 },  // 基线 余量 30.0000
            {   0.0, 315.0,  -90.000000000,    0.000000000,    0.000000000 },  // 基线 余量 30.0000
            {   1.0,   0.0,  -89.000000000,    0.000000000,    0.000000000 },  // 基线 余量 31.0000
            {   1.0,  45.0,   -4.874090624,  -90.710456543,  -84.419193052 },  // 本波 余量 29.2895
            {   1.0,  90.0,   -5.563349998,   88.995268292,   84.437500000 },  // 本波 余量 31.0047
            {   1.0, 135.0,   -6.288375987,  -90.710456543,  -84.419193052 },  // 本波 余量 29.2895
            {   1.0, 180.0,  -91.000000000,    0.000000000,    0.000000000 },  // 基线 余量 29.0000
            {   1.0, 225.0,  -90.707142682,    0.000000000,   -0.707088830 },  // 基线 余量 29.2929
            {   1.0, 270.0,  -90.000000000,    0.000000000,   -1.000000000 },  // 基线 余量 30.0000
            {   1.0, 315.0,  -89.292857318,    0.000000000,   -0.707088830 },  // 基线 余量 30.7071
            {  10.0,   0.0,  -80.000000000,    0.000000000,    0.000000000 },  // 基线 余量 40.0000
            {  10.0,  45.0,    1.883252402,  -97.082140036,  -84.815813883 },  // 本波 余量 22.9179
            {  10.0,  90.0,   -5.077334048, -100.038593318,  -85.000000000 },  // 本波 余量 19.9614
            {  10.0, 135.0,  -12.330899819,  -97.082140036,  -84.815813883 },  // 本波 余量 22.9179
            {  10.0, 180.0, -100.000000000,    0.000000000,    0.000000000 },  // 基线 余量 20.0000
            {  10.0, 225.0,  -97.107076110,    0.000000000,   -7.053022130 },  // 基线 余量 22.8929
            {  10.0, 270.0,  -90.000000613,    0.000003477,  -10.000000000 },  // 基线 余量 30.0000
            {  10.0, 315.0,  -82.892923890,    0.000000000,   -7.053022130 },  // 基线 余量 37.1071
            {  30.0,   0.0,  -60.000000000,    0.000000000,    0.000000000 },  // 基线 余量 60.0000
            {  30.0,  45.0,   17.577043189,   69.233160827,   85.669050691 },  // 本波 余量 34.3309
            {  30.0,  90.0,   -4.331159947,   59.928996362,   86.250000000 },  // 本波 余量 33.7500
            {  30.0, 135.0,  -26.838265408,   69.233160827,   85.669050691 },  // 本波 余量 34.3309
            {  30.0, 180.0, -120.000000000,    0.000000000,    0.000000000 },  // 基线 余量 0.0000
            {  30.0, 225.0, -112.207654299,    0.000000000,  -20.704811055 },  // 基线 余量 7.7923
            {  30.0, 270.0,  -90.000000986,    0.000001708,  -30.000000000 },  // 基线 余量 30.0000
            {  30.0, 315.0,  -67.792345701,    0.000000000,  -20.704811055 },  // 基线 余量 52.2077
            {  45.0,   0.0,  -45.000000000,    0.000000000,    0.000000000 },  // 基线 余量 75.0000
            {  45.0,  45.0,   30.933229736,   59.928996362,   86.250000000 },  // 本波 余量 33.7500
            {  45.0,  90.0,   -3.979076259,   44.930859759,   87.187500000 },  // 本波 余量 32.8125
            {  45.0, 135.0,  -39.595549630,   59.928996362,   86.250000000 },  // 本波 余量 33.7500
            {  45.0, 180.0,  -50.625000000,  -90.000000000,  -84.375000000 },  // 本波 余量 30.0000
            {  45.0, 225.0,  -39.595549630,  -59.928996362,  -86.250000000 },  // 本波 余量 33.7500
            {  45.0, 270.0,  -90.000000000,    0.000000000,  -45.000000000 },  // 基线 余量 30.0000
            {  45.0, 315.0,  -54.735610317,    0.000000000,  -30.000000000 },  // 基线 余量 65.2644
            {  60.0,   0.0,  -30.000000000,    0.000000000,    0.000000000 },  // 基线 余量 90.0000
            {  60.0,  45.0,   46.637299293,   52.166567473,   86.735077744 },  // 本波 余量 33.2649
            {  60.0,  90.0,   -3.752011748,   29.946794830,   88.125000000 },  // 本波 余量 31.8750
            {  60.0, 135.0,  -54.899659740,   52.166567473,   86.735077744 },  // 本波 余量 33.2649
            {  60.0, 180.0,  -65.625000000,  -90.000000000,  -84.375000000 },  // 本波 余量 30.0000
            {  60.0, 225.0,  -54.899659740,  -52.166567473,  -86.735077744 },  // 本波 余量 33.2649
            {  60.0, 270.0,  -90.000000000,    0.000000000,  -60.000000000 },  // 基线 余量 30.0000
            {  60.0, 315.0,  -39.231520484,    0.000000000,  -37.761243907 },  // 基线 余量 80.7685
            {  90.0,   0.0,    0.000000000,    0.000000000,    0.000000000 },  // 基线 余量 120.0000
            {  90.0,  45.0,  -86.020923741,  -44.930859759,   87.187500000 },  // 本波 余量 32.8125
            {  90.0,  90.0,    0.000000000,   -0.000000000,   90.000000000 },  // 本波 余量 30.0000
            {  90.0, 135.0,   93.979076259,  -44.930859759,   87.187500000 },  // 本波 余量 26.0209
            {  90.0, 180.0,   95.625000000,   90.000000000,  -84.375000000 },  // 本波 余量 24.3750
            {  90.0, 225.0,   93.979076259,   44.930859759,  -87.187500000 },  // 本波 余量 26.0209
            {  90.0, 270.0,    0.000000000,    0.000000000,  -90.000000000 },  // 基线 余量 30.0000
            {  90.0, 315.0,   -0.000000000,    0.000000000,  -45.000000000 },  // 基线 余量 75.0000
        };

        const double kW230Deg = 3.14159265358979323846 / 180.0;
        const XnVec3 tipM{ 0.0, 0.0, 0.0 };
        for (int32_t i = 0; i < 56; ++i) {
            const double t = kExp[i].tilt * kW230Deg;
            const double p = kExp[i].az * kW230Deg;
            const XnAxis ax{ std::sin(t) * std::cos(p), std::sin(t) * std::sin(p), std::cos(t) };

            XnIkSolveDetail res;
            memset(&res, 0, sizeof(res));
            res.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
            XN_CHECK_STATUS(XnIk_SolveDetail(mmach, &tipM, &ax, &opts, &res));

            /* ① 能力面 + ② 零回归：关节角与期望表**逐值**相符 */
            XN_CHECK_NEAR(res.joints[0], kExp[i].q0, 1e-9, "W230：台摆轴角（度）");
            XN_CHECK_NEAR(res.joints[1], kExp[i].q1, 1e-9, "W230：头摆轴角（度）");
            XN_CHECK_NEAR(res.joints[2], kExp[i].q2, 1e-9, "W230：附加轴角（度）");
            /* 仍只产出 1 个候选（公共头 `include/XN/IK/Inverse.h:334`） */
            XN_CHECK_EQ(res.nCandidates, 1);
            XN_CHECK_EQ(res.branchSel, 0);

            /* ③ 公开保证：限位校核 + 独立 FK 往返校核 */
            int32_t bad = -1;
            XN_CHECK_STATUS(XnMachine_CheckJoint(mmach, res.joints, 6, &bad));
            XnIkVerify vf;
            memset(&vf, 0, sizeof(vf));
            vf.structSize = static_cast<int32_t>(sizeof(XnIkVerify));
            vf.nJoints = 6;
            vf.tip = tipM;
            vf.axis = ax;
            for (int32_t j = 0; j < 6; ++j) {
                vf.joints[j] = res.joints[j];
            }
            XN_CHECK_STATUS(XnIk_VerifyFk(mmach, &vf));
            XN_CHECK_TRUE(vf.axisErr <= 0.01);

            /* ④ 确定性（P6）：同一输入两次解 ⇒ 逐位相同 */
            XnIkSolveDetail res2;
            memset(&res2, 0, sizeof(res2));
            res2.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
            XN_CHECK_STATUS(XnIk_SolveDetail(mmach, &tipM, &ax, &opts, &res2));
            XN_CHECK_TRUE(memcmp(res.joints, res2.joints, sizeof(res.joints)) == 0);
            XN_CHECK_EQ(res.nCandidates, res2.nCandidates);
            XN_CHECK_EQ(res.branchSel, res2.branchSel);
        }

        /* ⑤ 契约：旋转核 `XnIk_RotMixed` 的 `out->n` **恒为 1**（一目标一候选）。
         *    ctx 须先按 **D4 预旋转**转到「零位刀轴 = +Z」的规范系（与产品
         *    `MakeSolveCtx` 同式）⇒ 此处按同式构造（`PreRotationMatrix`）。 */
        {
            double rm[9];
            PreRotationMatrix(XnVec3{ 1.0, 0.0, 0.0 }, rm);
            for (int32_t i = 0; i < 56; ++i) {
                const double t = kExp[i].tilt * kW230Deg;
                const double p = kExp[i].az * kW230Deg;
                const XnAxis ax{ std::sin(t) * std::cos(p), std::sin(t) * std::sin(p), std::cos(t) };
                XnIkRotCtx ctx;
                memset(&ctx, 0, sizeof(ctx));
                ctx.structSize = static_cast<int32_t>(sizeof(XnIkRotCtx));
                ctx.nRot = 3;
                ctx.mode = XN_IK_NEAREST;
                ctx.lockAxis = -1;
                ctx.idx[0] = 0;
                ctx.idx[1] = 1;
                ctx.idx[2] = 2;
                ctx.tolDeg = 0.01;
                ctx.rot[0].dir = XnVec3{ 0.0, 1.0, 0.0 };
                ctx.rot[1].dir = XnVec3{ 1.0, 0.0, 0.0 };
                ctx.rot[2].dir = XnVec3{ 0.0, 0.0, 1.0 };
                ctx.target = ApplyMat(rm, ax);
                ctx.rot[0].dir = ApplyMat(rm, ctx.rot[0].dir);
                ctx.rot[1].dir = ApplyMat(rm, ctx.rot[1].dir);
                ctx.rot[2].dir = ApplyMat(rm, ctx.rot[2].dir);
                XnIkRotBranches br;
                memset(&br, 0, sizeof(br));
                br.structSize = static_cast<int32_t>(sizeof(XnIkRotBranches));
                XN_CHECK_STATUS(XnIk_RotMixed(&ctx, &br));
                XN_CHECK_EQ(br.n, 1);          // 一目标一候选（契约不变）
            }
        }
    }

    /* ══════════════════════════════════════════════════════════════════════
     * W192（D-203 ④ 2 的 **D5**）：线性段**双计下游旋转**的回归断言。
     *
     * **缺陷**：线性解的系数列曾是 `after[i]·before[i]·dir_i`（`after[i]` = 平移
     * 关节**之后**的旋转连乘）⇒ **下游旋转被计了两次** ⇒ 线性解与 FK 不自洽。
     * **FRONT**（旋转全在平移之前）`after[i] ≡ I` ⇒ 该布局原本就对；**STRADDLE**
     * （旋转夹在平移中间）与 **BACK**（旋转排在平移之后）⇒ 系统性错
     * （离屏探针实测 2.025068341 / 4.747624082 mm）。
     *
     * **判据**（**公开 API**；夹具落在**真正被跑的路径**上）：
     *   ① **直接**：公开 `XnIk_LinSolve` 解出平移 ⇒ 按链内顺序装配 ⇒ 交给公开
     *      FK `XnIk_Forward` ⇒ 复现刀尖与目标之差 ≤ 1e-6 mm
     *      （**改前**：STRADDLE / BACK 必红 ⇒ 这就是 D5 的"牙齿"）。
     *   ② **端到端**：`XnIk_Solve` 对这两种布局必须**解出**且刀尖还原
     *      （**改前**：候选被求解层**自己**的 FK 往返校核作废 ⇒ 报
     *      `XN_IK_NO_SOLUTION` ⇒ 是"解不出"，不是"给错姿态"）。
     *   ③ 每个解都过**独立** FK 校核（`XnIk_VerifyFk`）⇒ 不给错姿态。
     * ══════════════════════════════════════════════════════════════════════ */
    {
        /* 目标刀尖（机床系，mm）：与离屏探针 `build/wave/w184/probe.cpp` 的 G8 组
         * **同值** ⇒ 两边的数字可直接对照。 */
        const XnVec3 tipT{ 10.0, 3.0, -5.0 };

        XnMachineOpts moS = TableHeadStraddleOpts();
        XnHandle machS = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &moS, &machS));
        XnMachineOpts moB = HeadHeadBackOpts();
        XnHandle machB = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &moB, &machB));

        /* ── ① 直接判据（线性解 ↔ 公开 FK 的自洽性）── */
        const double errS = LinSolveFkRoundTrip(machS, 2, tipT);
        const double errB = LinSolveFkRoundTrip(machB, 2, tipT);
        XN_CHECK_NEAR(errS, 0.0, 1e-6,
                      "W192 D5：STRADDLE（旋转夹在平移中间）的线性解须与 FK 自洽；"
                      "改前实测 2.025068341 mm");
        XN_CHECK_NEAR(errB, 0.0, 1e-6,
                      "W192 D5：BACK（旋转排在平移之后）的线性解须与 FK 自洽；"
                      "改前实测 4.747624082 mm");

        /* ── ② 端到端：STRADDLE（[旋Y][X][Y][Z][旋X]）── */
        const double qS[5] = { 20.0, 100.0, 200.0, -50.0, 15.0 };
        XnVec3 tipS;
        XnAxis axisS;
        XN_CHECK_STATUS(XnIk_Forward(machS, qS, 5, &tipS, &axisS));
        XnIkResult resS;
        memset(&resS, 0, sizeof(resS));
        resS.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XN_CHECK_STATUS(XnIk_Solve(machS, &tipS, &axisS, &opts, &resS));
        /* 刀尖还原：把解出的关节角代回**公开 FK**（`XnIkResult` 不带刀尖字段） */
        XnVec3 tipS2;
        XnAxis axisS2;
        XN_CHECK_STATUS(XnIk_Forward(machS, resS.joints, 5, &tipS2, &axisS2));
        XN_CHECK_NEAR(Dist(tipS2, tipS), 0.0, 1e-6,
                      "W192 D5：STRADDLE 端到端解的刀尖须还原目标（改前：无解）");
        XN_CHECK_NEAR(resS.joints[1], 100.0, 1e-9, "W192 D5：STRADDLE 的 X 平移角还原");
        XN_CHECK_NEAR(resS.joints[2], 200.0, 1e-9, "W192 D5：STRADDLE 的 Y 平移角还原");
        XN_CHECK_NEAR(resS.joints[3], -50.0, 1e-9, "W192 D5：STRADDLE 的 Z 平移角还原");
        /* ③ 独立 FK 校核（**不信任**本层自报的 `axisErr`） */
        XnIkVerify vfS;
        memset(&vfS, 0, sizeof(vfS));
        vfS.structSize = static_cast<int32_t>(sizeof(XnIkVerify));
        vfS.nJoints = 5;
        vfS.tip = tipS;
        vfS.axis = axisS;
        for (int32_t j = 0; j < 5; ++j) {
            vfS.joints[j] = resS.joints[j];
        }
        XN_CHECK_STATUS(XnIk_VerifyFk(machS, &vfS));
        XN_CHECK_NEAR(vfS.posErr, 0.0, 1e-6, "W192 D5：STRADDLE 的独立 FK 位置误差为 0");
        XN_CHECK_TRUE(vfS.axisErr <= 0.01);

        /* ── ② 端到端：BACK（[X][Y][Z][旋Y][旋X]）── */
        const double qB[5] = { 100.0, 200.0, -50.0, 20.0, 15.0 };
        XnVec3 tipB;
        XnAxis axisB;
        XN_CHECK_STATUS(XnIk_Forward(machB, qB, 5, &tipB, &axisB));
        XnIkResult resB;
        memset(&resB, 0, sizeof(resB));
        resB.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XN_CHECK_STATUS(XnIk_Solve(machB, &tipB, &axisB, &opts, &resB));
        XnVec3 tipB2;
        XnAxis axisB2;
        XN_CHECK_STATUS(XnIk_Forward(machB, resB.joints, 5, &tipB2, &axisB2));
        XN_CHECK_NEAR(Dist(tipB2, tipB), 0.0, 1e-6,
                      "W192 D5：BACK 端到端解的刀尖须还原目标（改前：无解）");
        XN_CHECK_NEAR(resB.joints[0], 100.0, 1e-9, "W192 D5：BACK 的 X 平移角还原");
        XN_CHECK_NEAR(resB.joints[1], 200.0, 1e-9, "W192 D5：BACK 的 Y 平移角还原");
        XN_CHECK_NEAR(resB.joints[2], -50.0, 1e-9, "W192 D5：BACK 的 Z 平移角还原");
        XnIkVerify vfB;
        memset(&vfB, 0, sizeof(vfB));
        vfB.structSize = static_cast<int32_t>(sizeof(XnIkVerify));
        vfB.nJoints = 5;
        vfB.tip = tipB;
        vfB.axis = axisB;
        for (int32_t j = 0; j < 5; ++j) {
            vfB.joints[j] = resB.joints[j];
        }
        XN_CHECK_STATUS(XnIk_VerifyFk(machB, &vfB));
        XN_CHECK_NEAR(vfB.posErr, 0.0, 1e-6, "W192 D5：BACK 的独立 FK 位置误差为 0");
        XN_CHECK_TRUE(vfB.axisErr <= 0.01);

        /* ── ④ **FRONT 逐位不变**的护栏（同一用例内、同一条线性解路径）──
         * T-T（旋转全在平移之前）的线性解**必须**逐位复现离屏探针的基线
         * （0x4059000000000000 / 0x4069000000000000 / 0xc049000000000000，
         * 与本文件 ⑬a′ 的基线同源）⇒ 若本波误扰了 FRONT，这三条**必红**。 */
        {
            XnMachineOpts moT = TableTableOpts();
            XnHandle machT = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnMachine_Create(fx.id, &moT, &machT));
            XnMachine miT;
            memset(&miT, 0, sizeof(miT));
            XN_CHECK_STATUS(XnMachine_Ask(machT, &miT));
            const double qT[5] = { 10.0, 15.0, 100.0, 200.0, -50.0 };
            XnVec3 tipT2;
            XnAxis axisT2;
            XN_CHECK_STATUS(XnIk_Forward(machT, qT, 5, &tipT2, &axisT2));
            XnIkLinCtx lcT;
            memset(&lcT, 0, sizeof(lcT));
            lcT.structSize = static_cast<int32_t>(sizeof(XnIkLinCtx));
            lcT.nLin = 3;
            lcT.nRot = 2;
            lcT.pad0 = 0;
            lcT.chain = &miT.chain;
            lcT.rotAngle[0] = 10.0;
            lcT.rotAngle[1] = 15.0;
            lcT.rotAngle[2] = 0.0;
            lcT.target = tipT2;
            XN_CHECK_STATUS(XnIk_LinSolve(&lcT));
            XN_CHECK_NEAR(lcT.value[0], 100.0, 1e-9, "W192：FRONT 的 X 平移角逐位不变");
            XN_CHECK_NEAR(lcT.value[1], 200.0, 1e-9, "W192：FRONT 的 Y 平移角逐位不变");
            XN_CHECK_NEAR(lcT.value[2], -50.0, 1e-9, "W192：FRONT 的 Z 平移角逐位不变");
        }
    }

    /* **W205（D-ω1 ＋ D-ω2）**：增量入口 `XnIk_SolveIncremental` 的**旋转步**
     * 契约——旋转增量必须落在**正确的关节**（绕 X 的 joint1，不是绕 Y 的
     * joint0）且**量纲一致**（弧度→度）。断言体见文件末尾的
     * `RunIncrementalRotationStep`（独立成函数而非独立用例：`TestMain.cpp` 的
     * 用例声明清单是全仓共享文件，本组**不新增用例名**、**不新建测试文件**）。 */
    RunIncrementalRotationStep(fx);

    /* **W215（D-4）**：**零位刀轴预旋转到 +Z** 的契约——卧式机（零位刀轴 = +X）
     * 必须**可解**（修前全不可解）、解**逐位确定**、**真不可达仍报错**、且与
     * 「R 旋转等价机」的解**逐位相同**（预旋转只是换坐标）。断言体见文件末尾的
     * `RunPreRotationZeroToolAxis`（独立成函数而非独立用例：`TestMain.cpp` 的
     * 用例声明清单是全仓共享文件，本组**不新增用例名**、**不新建测试文件**）。 */
    RunPreRotationZeroToolAxis(fx);

    TeardownPartition(&fx);
}

// ── 失败契约：版本自证、空指针、悬空句柄、关节数不符 ─────────────────────
XN_TEST(Unit, IkFailureContract)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts m = ThreeAxisOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnIkOpts opts = BaseIkOpts();
    XnIkResult res;
    memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkResult));

    const XnVec3 tip = XnVec3{ 10.0, 20.0, 30.0 };
    const XnAxis axis = XnVec3{ 0.0, 0.0, 1.0 };

    /* 版本自证：出参 structSize 不符 ⇒ 参数非法（绝不按旧布局解释）。 */
    XnIkResult badRes = res;
    badRes.structSize = static_cast<int32_t>(sizeof(XnIkResult)) + 1;
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tip, &axis, &opts, &badRes), XN_BAD_PARAM);

    /* 入参选项的 structSize 不符 ⇒ 参数非法。 */
    XnIkOpts badOpts = opts;
    badOpts.structSize = static_cast<int32_t>(sizeof(XnIkOpts)) + 1;
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tip, &axis, &badOpts, &res), XN_BAD_PARAM);

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, nullptr, &axis, &opts, &res), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tip, nullptr, &opts, &res), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tip, &axis, &opts, nullptr), XN_BAD_PARAM);

    /* 悬空机床句柄：世代不匹配 ⇒ 不得当成有效机床继续解算。 */
    XnHandle stale = mach ^ static_cast<XnHandle>(0x1000000);
    XN_CHECK_STATUS_EQ(XnIk_Solve(stale, &tip, &axis, &opts, &res), XN_STALE_HANDLE);

    /* 正运动学：关节数与链不符 / 空指针 ⇒ 参数非法。 */
    XnVec3 outTip;
    XnAxis outAxis;
    const double q[3] = { 0.0, 0.0, 0.0 };
    XN_CHECK_STATUS_EQ(XnIk_Forward(mach, q, 5, &outTip, &outAxis), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Forward(mach, nullptr, 3, &outTip, &outAxis), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Forward(mach, q, 3, nullptr, &outAxis), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Forward(mach, q, 3, &outTip, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Forward(stale, q, 3, &outTip, &outAxis), XN_STALE_HANDLE);

    /* **D-88：非有限浮点入参矩阵**（NaN / +Inf / −Inf ⇒ `XN_BAD_PARAM`；失败不改
     * 写出参；合法路径逐位等于修复前基线）。断言体见文件末尾的
     * `RunNonFiniteInputRejected`（独立成函数而非独立用例：`TestMain.cpp` 的
     * 用例声明清单是全仓共享文件，本组不跨组改它）。 */
    RunNonFiniteInputRejected(fx);

    /* **W205（D-ω3）**：增量入口的**关节行程**契约——超行程必须**报错**（与主
     * 路径同款既有错误码 `XN_MACH_LIMIT`）、**不裁剪**；行程内的合法输入不被
     * 误伤。改前实测：目标刀尖 X = 900 mm（限 ±500）时增量入口返回 **`XN_OK`**
     * 且 `joints[2] = 900.000000` ⇒ **报成功却不可执行** ⇒ 违反公共头不变量
     * 「超限解一律报错而不裁剪」。断言体见文件末尾的
     * `RunIncrementalTravelLimit`（不新增用例名、不新建测试文件）。 */
    RunIncrementalTravelLimit(fx);

    /* ★ W3ik：**批量 IK 公开门面 `XnIk_SolvePath`** 的**失败契约 / 前置条件**——
     *   `work` 帧**十二个**分量的非有限值（× {NaN, +Inf, −Inf}）、`tolDeg`、
     *   `prev[]`、版本头不符 ⇒ `XN_BAD_PARAM`，且**三个计数出参哨兵未改写**、
     *   **刀路逐字节未改写**；`tp == nullptr` ⇒ `XN_BAD_PARAM`；`opts` 与三个
     *   计数出参**可空**；空刀路 ⇒ `XN_OK` + 全 0。断言体见文件末尾的
     *   `RunSolvePathFacadeFailureContract`（**未新增用例名**）。 */
    RunSolvePathFacadeFailureContract(fx);

    TeardownPartition(&fx);
}

// ═══════════════════════════════════════════════════════════════════════════
//  批量 IK（W41：P0 栈缓冲区越界写的回归）
// ═══════════════════════════════════════════════════════════════════════════
//
//  **被钉住的缺陷**：`XnIk_SolvePath`（及其底座 `SolvePathCore`）的块缓冲
//  （`bcand` / `bcnt` / `bbad` / `pick`）是**固定容量栈数组**（容量 32），
//  而非 MIN_TURN 模式此前取 `blockSize = n`（n = Move 数）⇒ Move 数 > 32
//  时**栈缓冲区越界写**（内存破坏 / SIGSEGV；不是"结果不准"）。
//  真实 CAM 刀路的 Move 数动辄数百至数万 ⇒ 该入口在真实输入下不可用。
//
//  **本组用例钉住三件事**：
//  ① 越界消除：Move 数 33 / 100 / 10000 三档**不崩溃**（ASan 下无
//     stack-buffer-overflow），且**全部**刀位都被解出（不截断、不只解前 32 个）。
//  ② 逐位一致：批量解算的逐刀位结果（关节角 / 刀尖 / 刀轴 / 分类 / 锁死掩码）
//     与**逐点**解算**逐位相同**（`memcmp` 比位模式，不比十进制打印值）。
//  ③ 统计自洽：`XnIkPathStat` 的 `nOk` / `nBad` / `nLocked` / `lockedMask` /
//     `turnTotal` 与逐点解算的聚合一致。
//
//  **"逐位"为什么必须用 `memcmp`**：十进制打印会丢掉低位 ⇒ 只能证明"接近"，
//  不能证明"相同"。本组用例一律比**位模式**。

/// 批量解算的**块缓冲容量**（与 `Inverse.cpp` 的 `kMinTurnBlock` 同值）。
/// 用途：标注哪些档位**真的跨过了块边界**（历史越界点就在 32 的那一侧）。
constexpr int32_t kIkBlockSize = 32;

/// 角度归一到 (-180, 180]（**与 `Inverse.cpp` 的 `Wrap180` 逐字同式**）。
///
/// @note 必须逐字同式：`turnTotal` 要与批量侧**逐位**相等，公式不同则浮点
///       末位可能不同 ⇒ 假红。`std::fmod` 与 `fmod` 是同一个 libm 入口。
double Wrap180(double d)
{
    double w = fmod(d + 180.0, 360.0);
    if (w < 0.0) {
        w += 360.0;
    }
    return w - 180.0;
}

/// 取 double 的 IEEE-754 位模式（`uint64`）。
uint64_t DoubleBits(double v)
{
    uint64_t u = 0;
    memcpy(&u, &v, sizeof(u));
    return u;
}

/// FNV-1a 64 位摘要（对**位模式**逐字节累积）。
///
/// @note 为什么用摘要而不是逐点打印：10000 档逐点打印会把日志冲垮。摘要对
///       **任意一个比特**的差异都敏感 ⇒ 它是"逐位一致"的**可核对**代理：
///       两个版本的摘要相同 ⇒ 全部刀位的位模式相同；不同 ⇒ 必有刀位不同。
uint64_t Fnv1a(uint64_t h, const void* data, size_t n)
{
    const unsigned char* p = static_cast<const unsigned char*>(data);
    for (size_t k = 0; k < n; ++k) {
        h ^= static_cast<uint64_t>(p[k]);
        h *= 1099511628211ULL;
    }
    return h;
}

/// 构造第 i 个刀位的**可达**目标位姿：由 FK 从**已知的关节角**生成
/// （与 `IkFkIkRoundTrip` 同一手法——期望值来自正运动学本身，无外部权威解）。
///
/// @note 关节角取**确定性**三角函数（无随机数、无时间依赖）⇒ 逐位可复现：
///       两次构建得到**逐位相同**的刀路 ⇒ 修复前 / 修复后可直接比对位模式。
/// @note 五个参数**两两不同** ⇒ 不会被 GCC 融合成 `sincos`（AGENTS §3.2 禁 sincos）。
void MakeReachablePose(XnHandle mach, int32_t i, XnVec3* tip, XnAxis* axis)
{
    const double t = static_cast<double>(i);
    const double q[5] = {
        18.0 * sin(0.70 * t),   ///< B（旋转，±18°）
        12.0 * cos(0.50 * t),   ///< C（旋转，±12°）
        60.0 * sin(0.30 * t),   ///< X（平移，±60 mm）
        40.0 * cos(0.23 * t),   ///< Y（平移，±40 mm）
        25.0 * sin(0.17 * t)    ///< Z（平移，±25 mm）
    };
    (void)XnIk_Forward(mach, q, 5, tip, axis);
}

/// 构造一条进给 Move（刀尖 + 刀轴；其余字段按常规值填）。
XnMove MakeFeedMove(XnVec3 pt, XnAxis axis)
{
    XnMove mv;
    memset(&mv, 0, sizeof(mv));
    mv.structSize = static_cast<int32_t>(sizeof(XnMove));
    mv.kind = XN_MOVE_FEED;
    mv.tool = 1;
    mv.pt = pt;
    mv.axis = axis;
    mv.feed = 1000.0;
    mv.speedMode = XN_SPEED_RPM;
    mv.rpm = 3000.0;
    mv.rpmMax = 0.0;
    mv.arcPlane = XN_ARC_NONE;
    mv.arcSense = XN_ARC_CCW;
    mv.arcFull = 0;
    mv.center = XnVec3{ 0.0, 0.0, 0.0 };
    mv.radius = 0.0;
    mv.comp = XN_COMP_OFF;
    mv.link = XN_LINK_NONE;
    mv.jointValid = 0;
    mv.pad0 = 0;
    mv.a = 0.0;
    mv.b = 0.0;
    mv.c = 0.0;
    return mv;
}

// ── 长刀路：栈安全 + 批量/逐点逐位一致 + 统计自洽 ─────────────────────────
XN_TEST(Unit, IkBatchPathLongToolpathStackSafety)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts m = TableTableOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    /* 链的旋转关节号：从机床模型**取**，不写死（写死会在链定义变动时静默失配）。 */
    XnMachine machInfo;
    XN_CHECK_STATUS(XnMachine_Ask(mach, &machInfo));
    const int32_t nJoints = machInfo.chain.nJoints;
    int32_t ridx[3] = { -1, -1, -1 };
    int32_t nRot = 0;
    for (int32_t j = 0; j < nJoints; ++j) {
        const XnJointType jt = machInfo.chain.joints[j].type;
        if (jt == XN_JOINT_ROTARY || jt == XN_JOINT_MILLAR) {
            if (nRot < 3) {
                ridx[nRot] = j;
            }
            ++nRot;
        }
    }
    XN_CHECK_EQ(nRot, 2);                              // T-T：`[旋1][旋2][X][Y][Z]`
    XN_CHECK_EQ(kIkBlockSize, 32);                     // 块缓冲容量（与实现同值）

    /* 档位覆盖：{1, 31, 32} = 块内（含边界 32）；{33, 100, 10000} = **跨块**
     * ⇒ 历史越界点（Move 数 > 32 ⇒ 栈数组越界写）就在这几档。 */
    const int32_t sizes[6] = { 1, 31, 32, 33, 100, 10000 };

    for (int s = 0; s < 6; ++s) {
        const int32_t n = sizes[s];

        /* ① 造刀路：N 条 Move，刀位由 FK 反推 ⇒ **可达**（非手工编造坐标）。 */
        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
        XN_REQUIRE_TRUE(tp != nullptr);
        XN_CHECK_STATUS(XnToolpath_Reserve(tp, n));
        XnStatus pushSt = XN_OK;
        for (int32_t i = 0; i < n; ++i) {
            XnVec3 tip;
            XnAxis axis;
            MakeReachablePose(mach, i, &tip, &axis);
            const XnMove mv = MakeFeedMove(tip, axis);
            pushSt = XnToolpath_Push(tp, &mv);
            if (pushSt != XN_OK) {
                break;
            }
        }
        XN_CHECK_STATUS(pushSt);
        XN_CHECK_EQ(XnToolpath_Count(tp), n);

        /* ② 批量解算（逐刀位明细 + 统计）。明细数组从 Arena 取 ⇒ 10000 档不吃栈。 */
        XnIkMoveSolve* det = nullptr;
        XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnIkMoveSolve, n, &det));
        XN_REQUIRE_TRUE(det != nullptr);
        for (int32_t i = 0; i < n; ++i) {
            det[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
        }
        XnIkPathStat stat;
        memset(&stat, 0, sizeof(stat));
        stat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
        XnIkPathReq req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
        req.cap = n;
        req.out = det;
        req.stat = &stat;

        const XnIkOpts opts = BaseIkOpts();
        const XnStatus st = XnIkXf_SolvePath(mach, tp, &opts, &req);
        XN_CHECK_STATUS(st);                          // 刀位全部可达 ⇒ 无坏点
        if (st != XN_OK) {
            continue;                                 // 批量侧提前返回 ⇒ 本档不比对
        }
        XN_CHECK_EQ(req.nOut, n);
        XN_CHECK_EQ(stat.nOk + stat.nBad, n);
        XN_CHECK_EQ(stat.nOk, n);                     // **不截断**：全部刀位都解出
        XN_CHECK_EQ(stat.nBad, 0);

        /* ③ 逐点解（**滚动 prev**，与批量语义一致）⇒ 与批量明细**逐位**比对。
         *
         * 批量侧 `eff.prev` 在回填循环里**逐点推进**（函数作用域局部量 ⇒
         * 跨块自然延续）⇒ 逐点侧必须同样滚动，否则比的不是同一个解。 */
        double prev[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
        XnIkOpts oneOpts = opts;
        oneOpts.nPrev = nJoints;                      // prev 有效（首刀位取 0）
        XnIkSolveDetail one;
        int32_t mismatches = 0;
        int32_t firstMismatch = -1;
        int32_t nOkSeen = 0;
        int32_t nBadSeen = 0;
        int32_t nLockedSeen = 0;
        XnIkLockedMask unionSeen = 0;
        double turnSeen = 0.0;
        uint64_t digest = 1469598103934665603ULL;     // FNV-1a 偏移基

        for (int32_t i = 0; i < n; ++i) {
            const XnMove* view = nullptr;
            if (XnToolpath_At(tp, i, &view) != XN_OK) {
                ++mismatches;
                continue;
            }
            for (int32_t j = 0; j < 6; ++j) {
                oneOpts.prev[j] = prev[j];
            }
            memset(&one, 0, sizeof(one));
            one.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
            const XnStatus ost = XnIk_SolveDetail(mach, &view->pt, &view->axis, &oneOpts, &one);
            if (ost != XN_OK) {
                ++nBadSeen;
                ++mismatches;
                if (firstMismatch < 0) {
                    firstMismatch = i;
                }
                continue;
            }
            ++nOkSeen;
            if (one.lockedMask != 0) {
                ++nLockedSeen;
            }
            unionSeen = unionSeen | one.lockedMask;
            for (int32_t r = 0; r < nRot; ++r) {
                turnSeen += fabs(Wrap180(one.joints[ridx[r]] - prev[ridx[r]]));
            }
            memcpy(prev, one.joints, sizeof(prev));

            /* 逐位比对：关节角 / 求解分类 / 锁死掩码 / 关节数。 */
            if (memcmp(one.joints, det[i].joints, sizeof(det[i].joints)) != 0 ||
                one.status != det[i].status ||
                one.lockedMask != det[i].lockedMask ||
                one.nJoints != det[i].nJoints) {
                ++mismatches;
                if (firstMismatch < 0) {
                    firstMismatch = i;
                }
            }
            /* 刀尖 / 刀轴：由解出的关节角走 FK 复核，必须与批量明细**逐位**相同。 */
            XnVec3 ftip;
            XnAxis faxis;
            (void)XnIk_Forward(mach, one.joints, nJoints, &ftip, &faxis);
            if (memcmp(&ftip, &det[i].tip, sizeof(ftip)) != 0 ||
                memcmp(&faxis, &det[i].axis, sizeof(faxis)) != 0) {
                ++mismatches;
                if (firstMismatch < 0) {
                    firstMismatch = i;
                }
            }
            /* 就地回填：A/B/C 恒取**物理串联序**的旋转关节角；`jointValid` 置位。 */
            const XnMove* w = nullptr;
            if (XnToolpath_At(tp, i, &w) == XN_OK) {
                if (w->jointValid != 1 ||
                    w->a != one.joints[ridx[0]] ||
                    w->b != one.joints[ridx[1]]) {
                    ++mismatches;
                    if (firstMismatch < 0) {
                        firstMismatch = i;
                    }
                }
            }
            /* 位模式摘要（跨版本比对的代理量）。 */
            digest = Fnv1a(digest, &det[i].status, sizeof(det[i].status));
            digest = Fnv1a(digest, &det[i].lockedMask, sizeof(det[i].lockedMask));
            digest = Fnv1a(digest, det[i].joints, sizeof(det[i].joints));
            digest = Fnv1a(digest, &det[i].tip, sizeof(det[i].tip));
            digest = Fnv1a(digest, &det[i].axis, sizeof(det[i].axis));
        }

        /* ② 逐位一致（断言一次：避免 10000 档刷屏；首个不一致下标单独给出）。 */
        XN_CHECK_EQ(mismatches, 0);
        XN_CHECK_EQ(firstMismatch, -1);

        /* ③ 统计自洽：与逐点解算的聚合一致。 */
        XN_CHECK_EQ(stat.nOk, nOkSeen);
        XN_CHECK_EQ(stat.nBad, nBadSeen);
        XN_CHECK_EQ(stat.nLocked, nLockedSeen);
        XN_CHECK_EQ(static_cast<long long>(stat.lockedMask), static_cast<long long>(unionSeen));
        XN_CHECK_TRUE(memcmp(&stat.turnTotal, &turnSeen, sizeof(double)) == 0);

        /* ④ 门面一致性：`XnIk_SolvePath`（L8 公开门面）与 `XnIkXf_SolvePath`
         * （带明细）走**同一条** `SolvePathCore` ⇒ 计数必须一致；且**重解幂等**
         * （同一刀路解两次 ⇒ A/B/C 逐位相同，P6 确定性）。 */
        int32_t fOk = -1;
        int32_t fBad = -1;
        int32_t fLocked = -1;
        const XnStatus fst = XnIk_SolvePath(mach, tp, &opts, &fOk, &fBad, &fLocked);
        XN_CHECK_STATUS(fst);
        XN_CHECK_EQ(fOk, stat.nOk);
        XN_CHECK_EQ(fBad, stat.nBad);
        XN_CHECK_EQ(fLocked, stat.nLocked);
        const XnMove* last = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(tp, n - 1, &last));
        XN_REQUIRE_TRUE(last != nullptr);
        XN_CHECK_EQ(last->jointValid, 1);
        XN_CHECK_TRUE(last->a == det[n - 1].joints[ridx[0]]);
        XN_CHECK_TRUE(last->b == det[n - 1].joints[ridx[1]]);

        /* 位模式证据（十六进制）：首点 / 末点的旋转关节角 + 整档摘要。 */
        XN_NOTE("N=%-5d 块内=%-3s 摘要=0x%016llx 首点B=0x%016llx 首点C=0x%016llx 末点B=0x%016llx 末点C=0x%016llx turnTotal=%.17g",
                n, (n > kIkBlockSize) ? "否(跨块)" : "是",
                static_cast<unsigned long long>(digest),
                static_cast<unsigned long long>(DoubleBits(det[0].joints[ridx[0]])),
                static_cast<unsigned long long>(DoubleBits(det[0].joints[ridx[1]])),
                static_cast<unsigned long long>(DoubleBits(det[n - 1].joints[ridx[0]])),
                static_cast<unsigned long long>(DoubleBits(det[n - 1].joints[ridx[1]])),
                stat.turnTotal);
    }

    /* ★ W246：**MIN_TURN 分块 DP 的「多候选选优」**——多候选构型下 DP 逐位选哪一支。
     *   断言体独立成函数、**未新增用例名**（`TestMain.cpp` 的用例声明清单是全仓
     *   共享文件，不在本组路权内 ⇒ 同 `RunNonFiniteInputRejected` 的既有做法）。 */
    RunMinTurnDpMultiCandidate(fx);

    /* ★ W3ik：**批量 IK 公开门面 `XnIk_SolvePath`** 的成功路径契约（就地回填 /
     *   计数 / 机械不可达 ⇒ `XN_MACH_LIMIT` / 块内增量播种的连续性）——G6 的
     *   K-01 套件本轮起改测**这条路径** ⇒ 它必须「先正确、后快」。
     *   断言体见文件末尾的 `RunSolvePathFacadeContract`（**未新增用例名**、
     *   **未新建测试文件**、**未改 `tests/Framework/TestMain.cpp`**）。 */
    RunSolvePathFacadeContract(fx);

    XnArena_Destroy(arena);
    TeardownPartition(&fx);
}

// ── 坏点契约：`nBad > 0` ⇒ 返回 `XN_MACH_LIMIT`，但**统计照写** ───────────
XN_TEST(Unit, IkBatchPathBadPointContract)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts m = TableTableOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    /* 造一条 5 点刀路：**中间一点不可达**（刀尖远超行程 ⇒ 无有效候选）。
     * 坏点必须被如实标出，而不是"悄悄跳过"或"沿用上一组角度"。 */
    const int32_t n = 5;
    const int32_t badIdx = 2;
    XnToolpath* tp = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
    XN_REQUIRE_TRUE(tp != nullptr);
    XN_CHECK_STATUS(XnToolpath_Reserve(tp, n));
    for (int32_t i = 0; i < n; ++i) {
        XnMove mv;
        if (i == badIdx) {
            mv = MakeFeedMove(XnVec3{ 100000.0, 0.0, 0.0 }, XnVec3{ 0.0, 0.0, 1.0 });
        } else {
            XnVec3 tip;
            XnAxis axis;
            MakeReachablePose(mach, i, &tip, &axis);
            mv = MakeFeedMove(tip, axis);
        }
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));
    }
    XN_CHECK_EQ(XnToolpath_Count(tp), n);

    XnIkMoveSolve* det = nullptr;
    XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnIkMoveSolve, n, &det));
    XN_REQUIRE_TRUE(det != nullptr);
    for (int32_t i = 0; i < n; ++i) {
        det[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
    }
    XnIkPathStat stat;
    memset(&stat, 0, sizeof(stat));
    stat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
    XnIkPathReq req;
    memset(&req, 0, sizeof(req));
    req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
    req.cap = n;
    req.out = det;
    req.stat = &stat;

    const XnIkOpts opts = BaseIkOpts();
    const XnStatus st = XnIkXf_SolvePath(mach, tp, &opts, &req);
    XN_CHECK_STATUS_EQ(st, XN_MACH_LIMIT);            // 有坏点 ⇒ 拒绝出 NC

    /* 统计**照写**（统计正是本次批量解算的交付物）。 */
    XN_CHECK_EQ(stat.nBad, 1);
    XN_CHECK_EQ(stat.nOk, n - 1);
    XN_CHECK_EQ(stat.nOk + stat.nBad, n);

    /* 坏点：明细标为无解，且 Move 的 `jointValid` 必为 0（不得沿用上一组角度）。 */
    XN_CHECK_EQ(static_cast<long long>(det[badIdx].status),
                static_cast<long long>(XN_IK_NO_SOLUTION));
    const XnMove* bad = nullptr;
    XN_CHECK_STATUS(XnToolpath_At(tp, badIdx, &bad));
    XN_REQUIRE_TRUE(bad != nullptr);
    XN_CHECK_EQ(bad->jointValid, 0);

    /* 好点：已回填 A/B/C 且 `jointValid` 置位。 */
    const XnMove* good = nullptr;
    XN_CHECK_STATUS(XnToolpath_At(tp, 0, &good));
    XN_REQUIRE_TRUE(good != nullptr);
    XN_CHECK_EQ(good->jointValid, 1);

    XnArena_Destroy(arena);
    TeardownPartition(&fx);
}

// ═══════════════════════════════════════════════════════════════════════════
//  D-88：非有限浮点入参必被拒（NaN / +Inf / −Inf ⇒ XN_BAD_PARAM）
// ═══════════════════════════════════════════════════════════════════════════
//
//  **判据来源**：D-88 的全树浮点入参审计（方法论：**探针优先于读码**——判定只
//  来自实际喂值后的真实返回码；出参埋 `0x5A5A5A5A` 哨兵验"失败不改写出参"）。
//
//  **修复前实测**（pristine HEAD 构建的离屏探针，W48）：下列 **60 组**非有限
//  入参**全部**返回 `XN_OK`（`ret=0`）**且出参被改写**（哨兵被破坏）——
//  NaN 与任何值的比较恒为 false ⇒ 非有限值穿过一切范围判据直入位姿计算。
//
//  **本组用例钉住三件事**（判据是加强不是放松）：
//  ① **非有限必被拒**：每个浮点入参槽位 × {NaN, +Inf, −Inf} ⇒ `XN_BAD_PARAM`。
//  ② **失败不改写出参**：出参埋哨兵 ⇒ 失败后**逐字节**仍是哨兵。
//  ③ **合法路径没变**：合法入参返回 `XN_OK`，且出参**位模式**等于**修复前实测
//     基线**（下方常量，逐位相同 ⇒ 修复只加校验、不动合法路径的数值行为）。
//
//  **数组长度来源**（不得臆造新来源）：`XnIk_Forward` 用其**既有**长度形参 `n`
//  （且实现先校核 `n == chain.nJoints` 再遍历 ⇒ 上界受控、不越界）；本组的
//  `XnSingular_Resolve` 用其**既有**长度形参 `nPrev`（`prevJoints` 的声明有效
//  长度）。

namespace {

/// 非有限值样例（诊断用名 + 值）。
struct NonFiniteSample
{
    const char* name;  ///< 样例名（NaN / +Inf / −Inf）
    double      value; ///< 样例值
};

/// 出参哨兵字节（`0x5A5A5A5A` 的逐字节形态）。
constexpr unsigned char kOutSentinel = 0x5A;

/// 32 位出参哨兵值（`0x5A5A5A5A`）。
constexpr int32_t kOutSentinelI32 = 0x5A5A5A5A;

/// 逐字节填充哨兵。
/// @param p 目标缓冲区。
/// @param n 字节数。
void FillSentinel(void* p, size_t n)
{
    memset(p, kOutSentinel, n);
}

/// 出参是否**逐字节**保持哨兵（未被改写）。
/// @param p 出参缓冲区。
/// @param n 字节数。
/// @return 真 iff 全部字节仍为哨兵。
bool AllSentinel(const void* p, size_t n)
{
    const unsigned char* b = static_cast<const unsigned char*>(p);
    for (size_t k = 0; k < n; ++k) {
        if (b[k] != kOutSentinel) {
            return false;
        }
    }
    return true;
}

/// 版本化出参的**载荷区**是否逐字节保持哨兵（版本头 `structSize` 除外）。
/// @param p 出参缓冲区（首字段恒为 `structSize`，本仓为 4 字节）。
/// @param n 字节数。
/// @return 真 iff 除首 4 字节外全部字节仍为哨兵。
/// @note 版本头**必须**由调用方先写对（否则入口会在版本头校核处就返回
///       `XN_BAD_PARAM`，测的就不是"非有限守卫"而是"版本头不符"了）。
bool AllSentinelAfterHead(const void* p, size_t n)
{
    const unsigned char* b = static_cast<const unsigned char*>(p);
    for (size_t k = 4; k < n; ++k) {
        if (b[k] != kOutSentinel) {
            return false;
        }
    }
    return true;
}

/// 取 double 的位模式（`long long` 形态，供 `XN_CHECK_EQ` 逐位比对）。
/// @param v 待取位模式的 double。
/// @return 位模式（`uint64` 折叠为 `long long`；仅用于相等性比对）。
long long BitsOf(double v)
{
    return static_cast<long long>(DoubleBits(v));
}

/// 构造基准工件坐标系（与修复前探针**逐字段同值** ⇒ 基线可比）。
XnWcs ProbeBaseWcs()
{
    XnWcs w;
    memset(&w, 0, sizeof(w));
    w.frame.origin = XnVec3{ 12.0, -3.5, 7.25 };
    w.frame.z = XnVec3{ 0.0, 0.0, 1.0 };
    w.frame.x = XnVec3{ 1.0, 0.0, 0.0 };
    w.frame.y = XnVec3{ 0.0, 1.0, 0.0 };
    w.shift[0] = 1.5;
    w.shift[1] = -2.5;
    w.shift[2] = 3.25;
    w.rotary = 17.5;
    return w;
}

/// 构造合法的复合变换（`XnIkXf`）：`part` 与 `wcs.frame` 皆取标准刀尖参考系，
/// `wcs.shift` = {1.5, −2.5, 3.25}、`wcs.rotary` = 17.5。
/// @note 与离屏探针（W75）**同值** ⇒ 探针的"改前实测位模式"可直接作为
///       "合法路径逐位不变"的基线。
XnIkXf BaseXf()
{
    XnIkXf xf;
    memset(&xf, 0, sizeof(xf));
    xf.structSize = static_cast<int32_t>(sizeof(XnIkXf));
    xf.station = -1;
    xf.part = BaseFrame();
    xf.wcs.frame = BaseFrame();
    xf.wcs.shift[0] = 1.5;
    xf.wcs.shift[1] = -2.5;
    xf.wcs.shift[2] = 3.25;
    xf.wcs.rotary = 17.5;
    return xf;
}

/// 构造**合法**的旋转求解上下文（两轴闭式：基座轴 Y、次轴 X）。
///
/// @param nRot 旋转关节数（0..3；决定哪些 `rot[i].dir` 真被读）。
/// @note 字段取值与离屏探针（W89）**逐字段同值** ⇒ 探针实测的基线可直接用作
///       "合法路径逐位不变"的判据。
/// @note `rot[2].dir` = (0, 0, 1) 仅为**填充**：两轴构型下 `rot[2]` 不被读
///       （反向判据用）；`prev[]` / `tolDeg` 同样不被读。
XnIkRotCtx ProbeRotCtx(int32_t nRot)
{
    XnIkRotCtx c;
    memset(&c, 0, sizeof(c));
    c.structSize = static_cast<int32_t>(sizeof(XnIkRotCtx));
    c.nRot = nRot;
    c.mode = XN_IK_NEAREST;
    c.lockAxis = -1;
    c.idx[0] = 0;
    c.idx[1] = 1;
    c.idx[2] = 2;
    c.target = XnVec3{ 0.3, 0.4, 0.8660254037844386 };
    c.prev[0] = 0.0;
    c.prev[1] = 0.0;
    c.prev[2] = 0.0;
    c.tolDeg = 0.01;
    c.rot[0].dir = XnVec3{ 0.0, 1.0, 0.0 };
    c.rot[1].dir = XnVec3{ 1.0, 0.0, 0.0 };
    c.rot[2].dir = XnVec3{ 0.0, 0.0, 1.0 };
    return c;
}

/// D-88 非有限浮点入参矩阵的断言体（由 `Unit.IkFailureContract` 调用）。
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
void RunNonFiniteInputRejected(XnTestPartition& fx)
{
    XnMachineOpts m = TableTableOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnMachine machInfo;
    memset(&machInfo, 0, sizeof(machInfo));
    XN_CHECK_STATUS(XnMachine_Ask(mach, &machInfo));

    const NonFiniteSample bad[3] = {
        { "NaN", std::nan("") },
        { "+Inf", HUGE_VAL },
        { "-Inf", -HUGE_VAL }
    };

    // ═══ ① XnIk_Forward：关节角逐元素 ═════════════════════════════════════
    //
    // **合法基线**（修复前实测；同一 WSL 工具链下逐位可复现）：
    //   joints = {10, 15, 100, 200, −50}，T-T 五轴机，n = 5
    //   tip   = 99.08290343190433 / 206.1261175129397 / −13.949979446067168
    //   axis  = 0.16773125949652065 / −0.2588190451025208 / 0.9512512425641978
    //   （修复前实测位模式：tip 4058c54e4a323056 / 4069c409279830ec / c02be663b4b9761c；
    //     axis 3fc57837c906f813 / bfd0907dc1930691 / 3fee70a67222f685）
    //
    // **判据口径（负责人裁决 D-93）**：FK 结果经 libm `sin`/`cos`，**依赖末位**——
    // 换 glibc 版本可能差 1 ULP ⇒ **跨工具链硬编码位模式是"假红发生器"而不是判据**
    // ⇒ FK 派生量改用**容差**（1e-9，与本仓 `IkFkIkRoundTrip` 同口径）。
    // **"同工具链下逐位一致"的权威证据在离屏探针**（pristine 构建 vs 修复后构建，
    // tip/axis 六项位模式 `diff` 为空）——那才是跨构建比对的正确形态。
    // 下面 ③④⑤ 段里**精确可表示**的量（90°、45°、0.5/−0.25/0.125、11…55）
    // 仍用**位模式硬判据**：它们不经过 libm ⇒ 与工具链无关 ⇒ 判据更强、且不该放松。
    {
        const double q[5] = { 10.0, 15.0, 100.0, 200.0, -50.0 };
        XnVec3 tip;
        XnAxis axis;
        memset(&tip, 0, sizeof(tip));
        memset(&axis, 0, sizeof(axis));
        XN_CHECK_STATUS(XnIk_Forward(mach, q, 5, &tip, &axis));

        /* ③ 合法路径落在修复前基线的容差内（"修复没动合法路径"的硬证据）。 */
        XN_CHECK_NEAR(tip.x, 99.08290343190433, 1e-9, "FK 刀尖 x：与修复前基线一致（libm 末位容差）");
        XN_CHECK_NEAR(tip.y, 206.1261175129397, 1e-9, "FK 刀尖 y：与修复前基线一致（libm 末位容差）");
        XN_CHECK_NEAR(tip.z, -13.949979446067168, 1e-9, "FK 刀尖 z：与修复前基线一致（libm 末位容差）");
        XN_CHECK_NEAR(axis.x, 0.16773125949652065, 1e-9, "FK 刀轴 x：与修复前基线一致（libm 末位容差）");
        XN_CHECK_NEAR(axis.y, -0.2588190451025208, 1e-9, "FK 刀轴 y：与修复前基线一致（libm 末位容差）");
        XN_CHECK_NEAR(axis.z, 0.9512512425641978, 1e-9, "FK 刀轴 z：与修复前基线一致（libm 末位容差）");

        /* P6 确定性：同一输入两次求解 ⇒ 出参**逐位**相同。 */
        XnVec3 tip2;
        XnAxis axis2;
        XN_CHECK_STATUS(XnIk_Forward(mach, q, 5, &tip2, &axis2));
        XN_CHECK_TRUE(memcmp(&tip, &tip2, sizeof(tip)) == 0);
        XN_CHECK_TRUE(memcmp(&axis, &axis2, sizeof(axis)) == 0);

        /* ①② 逐槽位喂非有限值 ⇒ `XN_BAD_PARAM` + 出参逐字节未改写。 */
        for (int slot = 0; slot < 5; ++slot) {
            for (int b = 0; b < 3; ++b) {
                double qq[5] = { 10.0, 15.0, 100.0, 200.0, -50.0 };
                qq[slot] = bad[b].value;
                XnVec3 t2;
                XnAxis a2;
                FillSentinel(&t2, sizeof(t2));
                FillSentinel(&a2, sizeof(a2));
                XN_CHECK_STATUS_EQ(XnIk_Forward(mach, qq, 5, &t2, &a2), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(&t2, sizeof(t2)));
                XN_CHECK_TRUE(AllSentinel(&a2, sizeof(a2)));
            }
        }
    }

    // ═══ ② XnSingular_Distance：刀轴三分量 ════════════════════════════════
    //
    // **合法基线**（修复前实测位模式）：axis = {0, 0, 1} ⇒ 奇异距离 90°
    //   （= 4056800000000000）
    {
        const XnAxis legal = XnVec3{ 0.0, 0.0, 1.0 };
        double d = 0.0;
        XN_CHECK_STATUS(XnSingular_Distance(&machInfo.chain, &legal, &d));
        XN_CHECK_EQ(BitsOf(d), static_cast<long long>(0x4056800000000000ULL));

        for (int slot = 0; slot < 3; ++slot) {
            for (int b = 0; b < 3; ++b) {
                XnAxis ax = XnVec3{ 0.3, 0.4, 0.8660254037844386 };
                if (slot == 0) { ax.x = bad[b].value; }
                if (slot == 1) { ax.y = bad[b].value; }
                if (slot == 2) { ax.z = bad[b].value; }
                double d2 = 0.0;
                FillSentinel(&d2, sizeof(d2));
                XN_CHECK_STATUS_EQ(XnSingular_Distance(&machInfo.chain, &ax, &d2),
                                   XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(&d2, sizeof(d2)));
            }
        }
    }

    // ═══ ③ XnSingular_Resolve：上一刀位关节角逐元素 ═══════════════════════
    //
    // **合法基线**（修复前实测位模式）：prev = {11, 22, 33, 44, 55}、掩码
    //   0x1F（5 根轴全锁）⇒ joints[] 全部被回填为上一刀位的值。
    {
        XnSingularReport rep;
        memset(&rep, 0, sizeof(rep));
        rep.structSize = static_cast<int32_t>(sizeof(XnSingularReport));
        rep.cause = XN_SING_AXIS_COLLINEAR;
        rep.lockedMask = 0x1F;
        rep.lockedAxis = 0;
        rep.singDist = 0.0;

        const double legalPrev[5] = { 11.0, 22.0, 33.0, 44.0, 55.0 };
        double jl[5] = { 1.0, 2.0, 3.0, 4.0, 5.0 };
        XN_CHECK_STATUS(XnSingular_Resolve(&rep, legalPrev, 5, jl, 5));
        XN_CHECK_EQ(BitsOf(jl[0]), static_cast<long long>(0x4026000000000000ULL));
        XN_CHECK_EQ(BitsOf(jl[1]), static_cast<long long>(0x4036000000000000ULL));
        XN_CHECK_EQ(BitsOf(jl[2]), static_cast<long long>(0x4040800000000000ULL));
        XN_CHECK_EQ(BitsOf(jl[3]), static_cast<long long>(0x4046000000000000ULL));
        XN_CHECK_EQ(BitsOf(jl[4]), static_cast<long long>(0x404b800000000000ULL));

        for (int slot = 0; slot < 5; ++slot) {
            for (int b = 0; b < 3; ++b) {
                double prev[5] = { 11.0, 22.0, 33.0, 44.0, 55.0 };
                prev[slot] = bad[b].value;
                double j2[5];
                FillSentinel(j2, sizeof(j2));
                XN_CHECK_STATUS_EQ(XnSingular_Resolve(&rep, prev, 5, j2, 5), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(j2, sizeof(j2)));
            }
        }
    }

    // ═══ ④ XnIkXf_SwappedWcs：预旋转角 + 附加平移 + 基准坐标系 ═══════════
    //
    // **合法基线**（修复前实测位模式）：base.rotary = 17.5、base.shift =
    //   {1.5, −2.5, 3.25}、rotaryDeg = 45、shift = {0.5, −0.25, 0.125}
    //   ⇒ out.rotary = 62.5、out.shift = {2.0, −2.75, 3.375}
    {
        const XnWcs base = ProbeBaseWcs();
        const XnVec3 shift = XnVec3{ 0.5, -0.25, 0.125 };
        XnWcs out;
        memset(&out, 0, sizeof(out));
        XN_CHECK_STATUS(XnIkXf_SwappedWcs(&base, 45.0, &shift, &out));
        XN_CHECK_EQ(BitsOf(out.rotary), static_cast<long long>(0x404f400000000000ULL));
        XN_CHECK_EQ(BitsOf(out.shift[0]), static_cast<long long>(0x4000000000000000ULL));
        XN_CHECK_EQ(BitsOf(out.shift[1]), static_cast<long long>(0xc006000000000000ULL));
        XN_CHECK_EQ(BitsOf(out.shift[2]), static_cast<long long>(0x400b000000000000ULL));

        /* 预旋转角：NaN / ±Inf ⇒ 拒。 */
        for (int b = 0; b < 3; ++b) {
            XnWcs o1;
            FillSentinel(&o1, sizeof(o1));
            XN_CHECK_STATUS_EQ(XnIkXf_SwappedWcs(&base, bad[b].value, &shift, &o1),
                               XN_BAD_PARAM);
            XN_CHECK_TRUE(AllSentinel(&o1, sizeof(o1)));
        }
        /* 附加平移：逐分量 NaN / ±Inf ⇒ 拒。 */
        for (int slot = 0; slot < 3; ++slot) {
            for (int b = 0; b < 3; ++b) {
                XnVec3 sh = XnVec3{ 0.5, -0.25, 0.125 };
                if (slot == 0) { sh.x = bad[b].value; }
                if (slot == 1) { sh.y = bad[b].value; }
                if (slot == 2) { sh.z = bad[b].value; }
                XnWcs o2;
                FillSentinel(&o2, sizeof(o2));
                XN_CHECK_STATUS_EQ(XnIkXf_SwappedWcs(&base, 45.0, &sh, &o2), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(&o2, sizeof(o2)));
            }
        }
        /* 基准坐标系自身：`rotary` / `shift` / `frame` 的浮点字段 ⇒ 拒。 */
        for (int b = 0; b < 3; ++b) {
            XnWcs bs = base;
            bs.rotary = bad[b].value;
            XnWcs o3;
            FillSentinel(&o3, sizeof(o3));
            XN_CHECK_STATUS_EQ(XnIkXf_SwappedWcs(&bs, 45.0, &shift, &o3), XN_BAD_PARAM);
            XN_CHECK_TRUE(AllSentinel(&o3, sizeof(o3)));
        }
        for (int b = 0; b < 3; ++b) {
            XnWcs bs = base;
            bs.shift[1] = bad[b].value;
            XnWcs o4;
            FillSentinel(&o4, sizeof(o4));
            XN_CHECK_STATUS_EQ(XnIkXf_SwappedWcs(&bs, 45.0, &shift, &o4), XN_BAD_PARAM);
            XN_CHECK_TRUE(AllSentinel(&o4, sizeof(o4)));
        }
        for (int b = 0; b < 3; ++b) {
            XnWcs bs = base;
            bs.frame.origin.y = bad[b].value;
            XnWcs o5;
            FillSentinel(&o5, sizeof(o5));
            XN_CHECK_STATUS_EQ(XnIkXf_SwappedWcs(&bs, 45.0, &shift, &o5), XN_BAD_PARAM);
            XN_CHECK_TRUE(AllSentinel(&o5, sizeof(o5)));
        }
    }

    // ═══ ⑤ XnIk_Solve / XnIk_SolveDetail：XnIkOpts 的浮点入参 ═════════════
    //
    // **合法基线**（离屏探针实测位模式，修复前后**逐字节相同**）：三轴机、
    // tip = {10, 20, 30}、axis = {0, 0, 1}、`opts.work` 全零（"未给工件系"）、
    // `opts.tolDeg = 0`（<= 0 ⇒ 默认 0.01，**合法值**）⇒ joints = {10, 20, 30}、
    // axisErr = +0.0。三组值**不经过 libm** ⇒ 用**位模式**硬判据。
    {
        XnMachineOpts m3 = ThreeAxisOpts();
        XnHandle mach3 = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &m3, &mach3));

        const XnVec3 tip3 = XnVec3{ 10.0, 20.0, 30.0 };
        const XnAxis ax3 = XnVec3{ 0.0, 0.0, 1.0 };
        const XnIkOpts o3 = BaseIkOpts();

        XnIkResult r3;
        memset(&r3, 0, sizeof(r3));
        r3.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XN_CHECK_STATUS(XnIk_Solve(mach3, &tip3, &ax3, &o3, &r3));
        XN_CHECK_EQ(BitsOf(r3.joints[0]), static_cast<long long>(0x4024000000000000ULL));
        XN_CHECK_EQ(BitsOf(r3.joints[1]), static_cast<long long>(0x4034000000000000ULL));
        XN_CHECK_EQ(BitsOf(r3.joints[2]), static_cast<long long>(0x403e000000000000ULL));
        XN_CHECK_EQ(BitsOf(r3.axisErr), static_cast<long long>(0x0000000000000000ULL));

        /* 合法且**非平凡**的工件系（origin.x = 100）⇒ joints[0] = 110：
         * 证明 `opts.work` **确实被消费** ⇒ NaN 工件系不是"无害的"。 */
        XnIkOpts o3w = o3;
        o3w.work = BaseFrame();
        o3w.work.origin.x = 100.0;
        XnIkResult r3w;
        memset(&r3w, 0, sizeof(r3w));
        r3w.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XN_CHECK_STATUS(XnIk_Solve(mach3, &tip3, &ax3, &o3w, &r3w));
        XN_CHECK_EQ(BitsOf(r3w.joints[0]), static_cast<long long>(0x405b800000000000ULL));

        /* `tolDeg` 非有限 ⇒ 拒（`XN_BAD_PARAM`）+ 出参**载荷区**哨兵未改写。 */
        for (int b = 0; b < 3; ++b) {
            XnIkOpts badOpts = o3;
            badOpts.tolDeg = bad[b].value;
            XnIkResult rr;
            FillSentinel(&rr, sizeof(rr));
            rr.structSize = static_cast<int32_t>(sizeof(XnIkResult));
            XN_CHECK_STATUS_EQ(XnIk_Solve(mach3, &tip3, &ax3, &badOpts, &rr), XN_BAD_PARAM);
            XN_CHECK_TRUE(AllSentinelAfterHead(&rr, sizeof(rr)));
        }
        /* `work` 帧的浮点分量（非有限 ⇒ 拒）：逐个向量各取一个分量
         * （`origin` / `z` / `x` / `y` —— 头注的四个向量）。 */
        for (int slot = 0; slot < 4; ++slot) {
            for (int b = 0; b < 3; ++b) {
                XnIkOpts badOpts = o3;
                badOpts.work = BaseFrame();
                if (slot == 0) { badOpts.work.origin.x = bad[b].value; }
                if (slot == 1) { badOpts.work.z.x = bad[b].value; }
                if (slot == 2) { badOpts.work.x.y = bad[b].value; }
                if (slot == 3) { badOpts.work.y.z = bad[b].value; }
                XnIkResult rr;
                FillSentinel(&rr, sizeof(rr));
                rr.structSize = static_cast<int32_t>(sizeof(XnIkResult));
                XN_CHECK_STATUS_EQ(XnIk_Solve(mach3, &tip3, &ax3, &badOpts, &rr),
                                   XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinelAfterHead(&rr, sizeof(rr)));
            }
        }
    }

    // ═══ ⑥ XnIk_SolveIncremental：XnIkOpts 的浮点入参 ═════════════════════
    {
        const XnVec3 tipT = XnVec3{ 10.0, 20.0, 30.0 };
        const XnAxis axT = XnVec3{ 0.0, 0.0, 1.0 };
        for (int b = 0; b < 3; ++b) {
            XnIkOpts badOpts = BaseIkOpts();
            badOpts.tolDeg = bad[b].value;
            XnIkSolveDetail det;
            FillSentinel(&det, sizeof(det));
            det.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
            XN_CHECK_STATUS_EQ(XnIk_SolveIncremental(mach, &tipT, &axT, &badOpts, &det),
                               XN_BAD_PARAM);
            XN_CHECK_TRUE(AllSentinelAfterHead(&det, sizeof(det)));
        }
    }

    // ═══ ⑦ XnIkXf_SolveMove：XnIkOpts 的浮点入参 ══════════════════════════
    {
        const XnMove mv = MakeFeedMove(XnVec3{ 10.0, 20.0, 30.0 }, XnVec3{ 0.0, 0.0, 1.0 });
        for (int b = 0; b < 3; ++b) {
            XnIkOpts badOpts = BaseIkOpts();
            badOpts.tolDeg = bad[b].value;
            XnIkMoveSolve ms;
            FillSentinel(&ms, sizeof(ms));
            ms.structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
            XN_CHECK_STATUS_EQ(XnIkXf_SolveMove(mach, &mv, &badOpts, &ms), XN_BAD_PARAM);
            XN_CHECK_TRUE(AllSentinelAfterHead(&ms, sizeof(ms)));
        }
    }

    // ═══ ⑦′ XnIkXf_SolveMove：`XnMove` 承载的浮点（**W103 逐键核完**）════════
    //
    // **PRE-EXISTING**（6 键：`pt` 三分量 + `axis` 三分量）：本入口**只**把这两个
    // 字段交给 `XnIk_SolveDetail`（`src/IK/PostXf.cpp` 的
    // `XnIk_SolveDetail(mach, &mv->pt, &mv->axis, opts, &det)`），而该被委派入口
    // **既有**守卫 `xn_ik::Vec3Finite(*tip)` / `Vec3Finite(*axis)`
    // （`src/IK/Inverse.cpp`）逐分量拒非有限 ⇒ `XN_BAD_PARAM`；本入口**原样透传**
    // 该状态码且在写 `*out` **之前**返回 ⇒ 失败时出参**逐字节未改写**（哨兵实测）。
    // **既有守卫的判据与错误码一字不动**（D-102 ①）⇒ 本批**不加**冗余守卫
    // （冗余守卫只会把"机床句柄非法 + 非有限入参"的报错次序从 `XN_STALE_HANDLE`
    // 改成 `XN_BAD_PARAM`，**无收益**）。
    // **NA**（10 键：关节角 `a`/`b`/`c`、`center` 三分量、`feed`、`rpm`、`rpmMax`、
    // `radius`）：本入口**零读点** ⇒ D-94「不读 ⇒ 不判」⇒ 非有限**不拒**
    // （**反向判据**：喂 NaN 仍 `XN_OK` 且出参与合法基线**逐字节相同** ⇒ 防后人
    // 误加守卫、误拒合法调用方）。
    {
        XnVec3 tipW;
        XnAxis axisW;
        MakeReachablePose(mach, 0, &tipW, &axisW);          // 可达位姿（保证能解）
        const XnMove goodMv = MakeFeedMove(tipW, axisW);
        const XnIkOpts okOpts = BaseIkOpts();

        /* 合法基线（NA 反向判据的比对基准）。 */
        XnIkMoveSolve baseMs;
        memset(&baseMs, 0, sizeof(baseMs));
        baseMs.structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
        XN_CHECK_STATUS(XnIkXf_SolveMove(mach, &goodMv, &okOpts, &baseMs));

        /* ① PRE-EXISTING：`pt` / `axis` 逐分量非有限 ⇒ 拒 + 出参逐字节未改写。 */
        for (int slot = 0; slot < 6; ++slot) {
            for (int b = 0; b < 3; ++b) {
                XnMove mvW = goodMv;
                if (slot == 0) { mvW.pt.x = bad[b].value; }
                if (slot == 1) { mvW.pt.y = bad[b].value; }
                if (slot == 2) { mvW.pt.z = bad[b].value; }
                if (slot == 3) { mvW.axis.x = bad[b].value; }
                if (slot == 4) { mvW.axis.y = bad[b].value; }
                if (slot == 5) { mvW.axis.z = bad[b].value; }
                XnIkMoveSolve ms;
                FillSentinel(&ms, sizeof(ms));
                ms.structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
                XN_CHECK_STATUS_EQ(XnIkXf_SolveMove(mach, &mvW, &okOpts, &ms),
                                   XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinelAfterHead(&ms, sizeof(ms)));
            }
        }

        /* ② NA：其余字段非有限 ⇒ **不拒**，且出参与合法基线**逐字节相同**。 */
        for (int slot = 0; slot < 10; ++slot) {
            for (int b = 0; b < 3; ++b) {
                XnMove mvW = goodMv;
                if (slot == 0) { mvW.a = bad[b].value; }
                if (slot == 1) { mvW.b = bad[b].value; }
                if (slot == 2) { mvW.c = bad[b].value; }
                if (slot == 3) { mvW.center.x = bad[b].value; }
                if (slot == 4) { mvW.center.y = bad[b].value; }
                if (slot == 5) { mvW.center.z = bad[b].value; }
                if (slot == 6) { mvW.feed = bad[b].value; }
                if (slot == 7) { mvW.rpm = bad[b].value; }
                if (slot == 8) { mvW.rpmMax = bad[b].value; }
                if (slot == 9) { mvW.radius = bad[b].value; }
                XnIkMoveSolve ms;
                memset(&ms, 0, sizeof(ms));
                ms.structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
                XN_CHECK_STATUS(XnIkXf_SolveMove(mach, &mvW, &okOpts, &ms));
                XN_CHECK_EQ(memcmp(&ms, &baseMs, sizeof(ms)), 0);
            }
        }
        XN_NOTE("W103 IkXf_SolveMove：pt/axis 非有限 ⇒ 既有守卫（Inverse.cpp 的 "
                "Vec3Finite）拒（XN_BAD_PARAM）+ 出参哨兵未改写；其余 10 键零读点 ⇒ "
                "非有限不拒且出参逐字节不变");
    }

    // ═══ ⑧ XnIkXf_ApplyPoint：XnIkXf 的浮点入参 ══════════════════════════
    //
    // **合法基线**（离屏探针实测，修复前后**逐字节相同**）：`part` 与
    // `wcs.frame` 皆取标准刀尖参考系、`wcs.shift` = {1.5, −2.5, 3.25}、
    // `wcs.rotary` = 17.5 ⇒ pMachine = (5.0230535173968072, 19.581397010007272,
    // 33.25)。该值**经 libm sin/cos** ⇒ 按负责人裁决 D-93 用**容差**判据
    // （跨工具链硬编码位模式是"假红发生器"）。
    {
        const XnIkXf xf = BaseXf();
        const XnVec3 p = XnVec3{ 10.0, 20.0, 30.0 };
        XnVec3 pm;
        memset(&pm, 0, sizeof(pm));
        XN_CHECK_STATUS(XnIkXf_ApplyPoint(&xf, &p, &pm));
        XN_CHECK_NEAR(pm.x, 5.0230535173968072, 1e-9, "合法路径：机床系 x 与修复前基线一致");
        XN_CHECK_NEAR(pm.y, 19.581397010007272, 1e-9, "合法路径：机床系 y 与修复前基线一致");
        XN_CHECK_NEAR(pm.z, 33.25, 1e-9, "合法路径：机床系 z 与修复前基线一致");

        for (int slot = 0; slot < 4; ++slot) {
            for (int b = 0; b < 3; ++b) {
                XnIkXf bx = xf;
                if (slot == 0) { bx.wcs.rotary = bad[b].value; }
                if (slot == 1) { bx.part.origin.x = bad[b].value; }
                if (slot == 2) { bx.wcs.shift[1] = bad[b].value; }
                if (slot == 3) { bx.wcs.frame.z.x = bad[b].value; }
                XnVec3 o2;
                FillSentinel(&o2, sizeof(o2));
                XN_CHECK_STATUS_EQ(XnIkXf_ApplyPoint(&bx, &p, &o2), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(&o2, sizeof(o2)));
            }
        }
    }

    // ═══ ⑨ XnIkXf_ApplyAxis：XnIkXf 的浮点入参 ══════════════════════════
    {
        const XnIkXf xf = BaseXf();
        const XnAxis a = XnVec3{ 0.0, 0.0, 1.0 };
        XnAxis am;
        memset(&am, 0, sizeof(am));
        XN_CHECK_STATUS(XnIkXf_ApplyAxis(&xf, &a, &am));
        XN_CHECK_EQ(BitsOf(am.x), static_cast<long long>(0x0000000000000000ULL));
        XN_CHECK_EQ(BitsOf(am.y), static_cast<long long>(0x0000000000000000ULL));
        XN_CHECK_EQ(BitsOf(am.z), static_cast<long long>(0x3ff0000000000000ULL));

        for (int slot = 0; slot < 2; ++slot) {
            for (int b = 0; b < 3; ++b) {
                XnIkXf bx = xf;
                if (slot == 0) { bx.wcs.rotary = bad[b].value; }
                if (slot == 1) { bx.wcs.frame.z.x = bad[b].value; }
                XnAxis o2;
                FillSentinel(&o2, sizeof(o2));
                XN_CHECK_STATUS_EQ(XnIkXf_ApplyAxis(&bx, &a, &o2), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(&o2, sizeof(o2)));
            }
        }
    }

    // ═══ ⑩ 批量解算：XnIkOpts 的浮点入参 ⇒ 刀路**不就地回填** ════════════
    //
    // **为什么这一段最关键**：批量入口是**就地回填**刀路的（ADR-5）⇒ 若
    // 非有限容差被放行，**未校核的解会被写进刀路**（过切 / 撞刀风险）。
    {
        XnArena* arena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
        for (int32_t i = 0; i < 4; ++i) {
            const XnMove mv =
                MakeFeedMove(XnVec3{ 10.0 * i, 20.0, 30.0 }, XnVec3{ 0.0, 0.0, 1.0 });
            XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));
        }
        XnIkOpts badOpts = BaseIkOpts();
        badOpts.tolDeg = std::nan("");

        /* ⑩a `XnIkXf_SolvePath`：拒 + `req.nOut` 未改写 + 刀路未被回填。 */
        XnIkMoveSolve detail[4];
        XnIkPathStat st;
        memset(&st, 0, sizeof(st));
        st.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
        XnIkPathReq req;
        FillSentinel(&req, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
        req.cap = 4;
        req.out = detail;
        req.stat = &st;
        XN_CHECK_STATUS_EQ(XnIkXf_SolvePath(mach, tp, &badOpts, &req), XN_BAD_PARAM);
        XN_CHECK_EQ(static_cast<long long>(req.nOut), static_cast<long long>(kOutSentinelI32));
        for (int32_t i = 0; i < XnToolpath_Count(tp); ++i) {
            const XnMove* mv = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(tp, i, &mv));
            XN_CHECK_EQ(static_cast<long long>(mv->jointValid), 0LL);
            XN_CHECK_TRUE(mv->a == 0.0);
            XN_CHECK_TRUE(mv->b == 0.0);
            XN_CHECK_TRUE(mv->c == 0.0);
        }

        /* ⑩b `XnIk_SolvePath`：拒 + 三个计数出参**逐个**未被改写
         * （修复前：失败路径把未初始化的 `stat` 读出来写进出参 ⇒ UB + 垃圾值）。 */
        int32_t nOk = kOutSentinelI32;
        int32_t nBad = kOutSentinelI32;
        int32_t nLocked = kOutSentinelI32;
        XN_CHECK_STATUS_EQ(XnIk_SolvePath(mach, tp, &badOpts, &nOk, &nBad, &nLocked),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(static_cast<long long>(nOk), static_cast<long long>(kOutSentinelI32));
        XN_CHECK_EQ(static_cast<long long>(nBad), static_cast<long long>(kOutSentinelI32));
        XN_CHECK_EQ(static_cast<long long>(nLocked), static_cast<long long>(kOutSentinelI32));

        XnArena_Destroy(arena);
    }

    // ═══ ⑪ `XnIkOpts.prev[]`：被读槽位须有限（D-94 族级登记的**数组**路径）══
    //
    // `prev[]` 是**数组** ⇒ 门禁的逐字段清单枚举不到它（盲区 B 类）⇒ 本段
    // 覆盖的是**族级登记**所声称的那条间接路径。
    {
        XnVec3 tipR;
        XnAxis axR;
        MakeReachablePose(mach, 0, &tipR, &axR);

        /* `nPrev == chain.nJoints` ⇒ `prev` 真被读 ⇒ 六个槽位逐元素须有限。 */
        XnIkOpts base = BaseIkOpts();
        base.nPrev = 5;                          // == T-T 链的关节数
        for (int b = 0; b < 3; ++b) {
            XnIkOpts badOpts = base;
            for (int j = 0; j < 6; ++j) {
                badOpts.prev[j] = 0.0;
            }
            badOpts.prev[0] = bad[b].value;
            XnIkResult rr;
            FillSentinel(&rr, sizeof(rr));
            rr.structSize = static_cast<int32_t>(sizeof(XnIkResult));
            XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tipR, &axR, &badOpts, &rr), XN_BAD_PARAM);
            XN_CHECK_TRUE(AllSentinelAfterHead(&rr, sizeof(rr)));
        }
        /* **反向判据**：`nPrev` 与链关节数不符 ⇒ `prev` **不被读** ⇒ 不判
         * （避免过度校验：未读的槽位里是什么值与本层无关）⇒ 合法调用仍过。 */
        XnIkOpts mism = BaseIkOpts();
        mism.nPrev = 3;                          // != 链关节数 5 ⇒ prev 不被读
        mism.prev[0] = std::nan("");
        XnIkResult rOk;
        memset(&rOk, 0, sizeof(rOk));
        rOk.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XN_CHECK_STATUS(XnIk_Solve(mach, &tipR, &axR, &mism, &rOk));
    }

    // ═══ ⑫ 刀尖 / 刀轴的**三分量**（W81 组 P0：12 个无守卫键）════════════
    //
    // `tip` / `axis` 是 `XnVec3`（`XnAxis` 是它的**类型别名** ⇒ 同一组三分量）。
    // 改前这 12 键**实现读了却没有非有限守卫** ⇒ 危害实测（W80 探针）：
    // ① `XnSingular_Detect(axis=NaN)` ⇒ `XN_OK`、cause=**0**（`XN_SING_NONE`）、
    //    mask=**0**、singDist=**90** ⇒ 奇异位形被**静默漏报**（D-98：漏报 = 过切）；
    //    `axis=+Inf` ⇒ cause=1 但 mask=**0x2**（错轴）＝ **误报**。
    // ② `XnIk_Solve` / `XnIk_SolveDetail`（tip=NaN）⇒ `XN_MACH_LIMIT(196611)`
    //    ⇒ 误分类成"超行程"而非"参数非法"。
    // ③ `XnIk_SolveIncremental`（tip=NaN）⇒ `XN_OK` 且 `det.joints[2..4]=NaN`
    //    ⇒ **报成功却写出 NaN 关节角**（最严重 ⇒ NaN 进 NC）。
    // 处置：非有限 ⇒ `XN_BAD_PARAM`，**置于任何落笔之前** ⇒ 出参逐字节未改写。
    {
        XnVec3 tipR;
        XnAxis axR;
        MakeReachablePose(mach, 0, &tipR, &axR);

        /* ⑫a `XnSingular_Detect`：刀轴三分量非有限 ⇒ 拒 + **三个出参都未被改写**。
         *
         * 基线取**合法值**（而非哨兵）⇒ 断言"出参一字未动"时**不读非法枚举**
         * （`cause` 若填哨兵 0x5A5A5A5A 则其枚举值越界 ⇒ 读它即 UB，D-109 ③）。
         * 合法基线：T-T 链首关节零位轴 = (0,1,0) ⇒ axis = (0,1,0) 恰共线 ⇒
         * cause = `XN_SING_AXIS_COLLINEAR`(1)、mask = 0x1、lockedAxis = 0、
         * singDist = +0.0。 */
        const XnAxis axSing = XnVec3{ 0.0, 1.0, 0.0 };
        XnSingularReport repOk;
        memset(&repOk, 0, sizeof(repOk));
        repOk.structSize = static_cast<int32_t>(sizeof(XnSingularReport));
        XN_CHECK_STATUS(XnSingular_Detect(mach, &axSing, &repOk));
        XN_CHECK_EQ(static_cast<long long>(repOk.cause),
                    static_cast<long long>(XN_SING_AXIS_COLLINEAR));
        XN_CHECK_EQ(static_cast<long long>(repOk.lockedMask), 1LL);
        XN_CHECK_EQ(static_cast<long long>(repOk.lockedAxis), 0LL);
        XN_CHECK_EQ(BitsOf(repOk.singDist), static_cast<long long>(0x0000000000000000ULL));

        for (int comp = 0; comp < 3; ++comp) {
            for (int b = 0; b < 3; ++b) {
                XnAxis axBad = axSing;
                if (comp == 0) { axBad.x = bad[b].value; }
                if (comp == 1) { axBad.y = bad[b].value; }
                if (comp == 2) { axBad.z = bad[b].value; }

                XnSingularReport rep;
                memset(&rep, 0, sizeof(rep));
                rep.structSize = static_cast<int32_t>(sizeof(XnSingularReport));
                rep.cause = XN_SING_AXIS_COLLINEAR;      // 合法基线值
                rep.lockedMask = 0x11;
                rep.lockedAxis = 3;
                rep.singDist = 12.5;
                XN_CHECK_STATUS_EQ(XnSingular_Detect(mach, &axBad, &rep), XN_BAD_PARAM);
                /* 三个出参**逐个**未被改写（失败路径不改写调用方出参）。 */
                XN_CHECK_EQ(static_cast<long long>(rep.cause),
                            static_cast<long long>(XN_SING_AXIS_COLLINEAR));
                XN_CHECK_EQ(static_cast<long long>(rep.lockedMask), 0x11LL);
                XN_CHECK_EQ(static_cast<long long>(rep.lockedAxis), 3LL);
                XN_CHECK_EQ(BitsOf(rep.singDist), BitsOf(12.5));
            }
        }

        /* ⑫b `XnIk_Solve` / `XnIk_SolveDetail` / `XnIk_SolveIncremental`：
         * 刀尖与刀轴的**三分量**逐个取非有限值 ⇒ 拒 + 出参**载荷区**未改写。
         * （改前：`XnIk_Solve`/`SolveDetail` 报 `XN_MACH_LIMIT`（误分类）、
         *   `SolveIncremental` 报 `XN_OK` 且写出 NaN 关节角 ⇒ 本段的判别性就在
         *   这三处返回值与出参上。） */
        for (int slot = 0; slot < 2; ++slot) {         // 0 = tip, 1 = axis
            for (int comp = 0; comp < 3; ++comp) {
                for (int b = 0; b < 3; ++b) {
                    XnVec3 tipBad = tipR;
                    XnAxis axBad = axR;
                    if (slot == 0) {
                        if (comp == 0) { tipBad.x = bad[b].value; }
                        if (comp == 1) { tipBad.y = bad[b].value; }
                        if (comp == 2) { tipBad.z = bad[b].value; }
                    } else {
                        if (comp == 0) { axBad.x = bad[b].value; }
                        if (comp == 1) { axBad.y = bad[b].value; }
                        if (comp == 2) { axBad.z = bad[b].value; }
                    }

                    XnIkOpts ok = BaseIkOpts();

                    XnIkResult rs;
                    FillSentinel(&rs, sizeof(rs));
                    rs.structSize = static_cast<int32_t>(sizeof(XnIkResult));
                    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tipBad, &axBad, &ok, &rs),
                                       XN_BAD_PARAM);
                    XN_CHECK_TRUE(AllSentinelAfterHead(&rs, sizeof(rs)));

                    XnIkSolveDetail det;
                    FillSentinel(&det, sizeof(det));
                    det.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
                    XN_CHECK_STATUS_EQ(XnIk_SolveDetail(mach, &tipBad, &axBad, &ok, &det),
                                       XN_BAD_PARAM);
                    XN_CHECK_TRUE(AllSentinelAfterHead(&det, sizeof(det)));

                    XnIkSolveDetail inc;
                    FillSentinel(&inc, sizeof(inc));
                    inc.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
                    XN_CHECK_STATUS_EQ(XnIk_SolveIncremental(mach, &tipBad, &axBad, &ok, &inc),
                                       XN_BAD_PARAM);
                    XN_CHECK_TRUE(AllSentinelAfterHead(&inc, sizeof(inc)));
                }
            }
        }

        /* ⑫c **零值 / 正常值路径逐位不变**（D-93：精确可表示量用位模式硬判据）：
         * 零分量**不是**非法值（三轴机基线的 `axis = {0,0,1}` 已有两个零分量）
         * ⇒ 本段只补一条"含零分量的刀尖照样解得出"的正向断言。 */
        {
            XnVec3 tipZero = tipR;
            tipZero.x = 0.0;                           // 零分量：合法
            XnIkResult rz;
            memset(&rz, 0, sizeof(rz));
            rz.structSize = static_cast<int32_t>(sizeof(XnIkResult));
            const XnIkOpts ok = BaseIkOpts();
            XN_CHECK_STATUS(XnIk_Solve(mach, &tipZero, &axR, &ok, &rz));
        }
    }

    // ═══ ⑬ W86 P0：`XnIk_LinSolve` 与 `XnSingular_Distance` 的链侧守卫 ═════
    //
    // **为什么这两条要单独钉**——① `XnIk_LinSolve` 的形参是**非 const** 指针 ⇒
    // 门禁按"出参方向"把它**排除** ⇒ `XnKinChain` / `XnJoint` 的浮点在这条
    // 路径上**从未被审计过**（改前实测 W84：`chain.toolFrame.origin.x = NaN`
    // ⇒ `XN_OK` 且 `ctx->value[0]` = NaN（0x7ff8000000000000）⇒ **NaN 进刀路
    // ⇒ NaN 进 NC**）；② `XnSingular_Distance` 的链由**调用方**给出 ⇒ "建机期
    // 已逐字段校验"这条推理**对它不成立**（改前实测 W84：`joints[0].dir.x =
    // NaN` ⇒ `XN_OK` 且 `*outDeg` = **90.0**——NaN 参与 `d < best` 比较恒假 ⇒
    // "最小角距"永不更新 ⇒ **假安全**信号；D-98：**漏报 = 过切**）。
    {
        // ⑬a `XnIk_LinSolve`：**合法路径逐位不变**（D-93：精确可表示量用位模式
        // 硬判据）——三轴机无旋转关节 ⇒ FK 退化为恒等映射 ⇒ 平移解**不经 libm**
        // ⇒ 精确等于目标刀尖（改前 / 改后位模式相同）。
        XnMachineOpts m3 = ThreeAxisOpts();
        XnHandle mach3 = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &m3, &mach3));
        XnMachine mi3;
        memset(&mi3, 0, sizeof(mi3));
        XN_CHECK_STATUS(XnMachine_Ask(mach3, &mi3));

        XnIkLinCtx lc;
        memset(&lc, 0, sizeof(lc));
        lc.structSize = static_cast<int32_t>(sizeof(XnIkLinCtx));
        lc.nLin = 3;
        lc.nRot = 0;
        lc.pad0 = 0;
        lc.chain = &mi3.chain;
        lc.rotAngle[0] = 0.0;
        lc.rotAngle[1] = 0.0;
        lc.rotAngle[2] = 0.0;
        lc.target = XnVec3{ 10.0, 20.0, 30.0 };
        FillSentinel(lc.value, sizeof(lc.value));
        XN_CHECK_STATUS(XnIk_LinSolve(&lc));
        XN_CHECK_EQ(BitsOf(lc.value[0]), static_cast<long long>(0x4024000000000000ULL));
        XN_CHECK_EQ(BitsOf(lc.value[1]), static_cast<long long>(0x4034000000000000ULL));
        XN_CHECK_EQ(BitsOf(lc.value[2]), static_cast<long long>(0x403e000000000000ULL));

        // ⑬a′ **FK 派生量用容差**（D-93：派生量不硬编码位模式——换 glibc 可能
        // 差 1 ULP ⇒ 跨工具链硬编码位模式是"假红发生器"）：T-T 五轴机，关节角
        // {10, 15, 100, 200, −50} ⇒ 由 FK 生成目标刀尖 ⇒ 平移解应还原
        // {100, 200, −50}。基线取**离屏探针实测**（改前 / 改后**逐位相同**：
        // 0x4059000000000000 / 0x4069000000000000 / 0xc049000000000000）。
        {
            const double q[5] = { 10.0, 15.0, 100.0, 200.0, -50.0 };
            XnVec3 tipTT;
            XnAxis axisTT;
            XN_CHECK_STATUS(XnIk_Forward(mach, &q[0], 5, &tipTT, &axisTT));
            XnIkLinCtx lcTT = lc;
            lcTT.chain = &machInfo.chain;
            lcTT.nLin = 3;
            lcTT.nRot = 2;
            lcTT.rotAngle[0] = 10.0;
            lcTT.rotAngle[1] = 15.0;
            lcTT.rotAngle[2] = 0.0;
            lcTT.target = tipTT;
            FillSentinel(lcTT.value, sizeof(lcTT.value));
            XN_CHECK_STATUS(XnIk_LinSolve(&lcTT));
            XN_CHECK_NEAR(lcTT.value[0], 100.0, 1e-9, "TT 平移解 x：与离屏探针基线一致");
            XN_CHECK_NEAR(lcTT.value[1], 200.0, 1e-9, "TT 平移解 y：与离屏探针基线一致");
            XN_CHECK_NEAR(lcTT.value[2], -50.0, 1e-9, "TT 平移解 z：与离屏探针基线一致");
        }

        // ⑬b `XnIk_LinSolve`：**逐个**被读浮点喂非有限 ⇒ `XN_BAD_PARAM` +
        // `ctx->value[]` **逐字节未改写**（哨兵）。被读字段清单：`ctx->rotAngle[0..2]`
        // （数组整体判）、`ctx->target` 三分量、链的 `joints[].dir` 与
        // `joints[].origin` 各三分量、`toolFrame.origin` 三分量。
        for (int slot = 0; slot < 3; ++slot) {              // ctx.rotAngle[slot]
            for (int bi = 0; bi < 3; ++bi) {
                XnIkLinCtx lcBad = lc;
                lcBad.rotAngle[slot] = bad[bi].value;
                FillSentinel(lcBad.value, sizeof(lcBad.value));
                XN_CHECK_STATUS_EQ(XnIk_LinSolve(&lcBad), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(lcBad.value, sizeof(lcBad.value)));
            }
        }
        for (int comp = 0; comp < 3; ++comp) {             // ctx.target 分量
            for (int bi = 0; bi < 3; ++bi) {
                XnIkLinCtx lcBad = lc;
                if (comp == 0) { lcBad.target.x = bad[bi].value; }
                if (comp == 1) { lcBad.target.y = bad[bi].value; }
                if (comp == 2) { lcBad.target.z = bad[bi].value; }
                FillSentinel(lcBad.value, sizeof(lcBad.value));
                XN_CHECK_STATUS_EQ(XnIk_LinSolve(&lcBad), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(lcBad.value, sizeof(lcBad.value)));
            }
        }
        for (int j = 0; j < 3; ++j) {                      // 链的 joints[j]
            for (int comp = 0; comp < 3; ++comp) {
                for (int bi = 0; bi < 3; ++bi) {
                    XnKinChain ch = mi3.chain;             // **调用方自带的链**
                    if (comp == 0) { ch.joints[j].dir.x = bad[bi].value; }
                    if (comp == 1) { ch.joints[j].dir.y = bad[bi].value; }
                    if (comp == 2) { ch.joints[j].dir.z = bad[bi].value; }
                    XnIkLinCtx lcBad = lc;
                    lcBad.chain = &ch;
                    FillSentinel(lcBad.value, sizeof(lcBad.value));
                    XN_CHECK_STATUS_EQ(XnIk_LinSolve(&lcBad), XN_BAD_PARAM);
                    XN_CHECK_TRUE(AllSentinel(lcBad.value, sizeof(lcBad.value)));

                    XnKinChain ch2 = mi3.chain;            // 同槽位的 origin
                    if (comp == 0) { ch2.joints[j].origin.x = bad[bi].value; }
                    if (comp == 1) { ch2.joints[j].origin.y = bad[bi].value; }
                    if (comp == 2) { ch2.joints[j].origin.z = bad[bi].value; }
                    XnIkLinCtx lcBad2 = lc;
                    lcBad2.chain = &ch2;
                    FillSentinel(lcBad2.value, sizeof(lcBad2.value));
                    XN_CHECK_STATUS_EQ(XnIk_LinSolve(&lcBad2), XN_BAD_PARAM);
                    XN_CHECK_TRUE(AllSentinel(lcBad2.value, sizeof(lcBad2.value)));
                }
            }
        }
        for (int comp = 0; comp < 3; ++comp) {             // toolFrame.origin
            for (int bi = 0; bi < 3; ++bi) {
                XnKinChain ch = mi3.chain;
                if (comp == 0) { ch.toolFrame.origin.x = bad[bi].value; }
                if (comp == 1) { ch.toolFrame.origin.y = bad[bi].value; }
                if (comp == 2) { ch.toolFrame.origin.z = bad[bi].value; }
                XnIkLinCtx lcBad = lc;
                lcBad.chain = &ch;
                FillSentinel(lcBad.value, sizeof(lcBad.value));
                XN_CHECK_STATUS_EQ(XnIk_LinSolve(&lcBad), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(lcBad.value, sizeof(lcBad.value)));
            }
        }
        // ⑬b′ **反向判据（不误拒）**：`minT` / `maxT`（行程）本入口**不读**
        // ⇒ 非有限值**不判**（对不读的字段做非有限校验属**过度校验**）。
        for (int bi = 0; bi < 3; ++bi) {
            XnKinChain ch = mi3.chain;
            ch.joints[1].minT = bad[bi].value;
            XnIkLinCtx lcOk = lc;
            lcOk.chain = &ch;
            XN_CHECK_STATUS(XnIk_LinSolve(&lcOk));
            XN_CHECK_EQ(BitsOf(lcOk.value[0]), static_cast<long long>(0x4024000000000000ULL));
        }

        // ⑬c `XnSingular_Distance`：**合法路径**（T-T 链首关节零位轴 = (0,1,0)
        // ⇒ 刀轴 (0,0,1) 与之**垂直** ⇒ 90°，精确可表示 ⇒ 位模式硬判据）。
        {
            const XnAxis ax = XnVec3{ 0.0, 0.0, 1.0 };
            double deg = 0.0;
            XN_CHECK_STATUS(XnSingular_Distance(&machInfo.chain, &ax, &deg));
            XN_CHECK_EQ(BitsOf(deg), static_cast<long long>(0x4056800000000000ULL));

            // 链侧**旋转关节**零位轴 `dir` 非有限 ⇒ 拒 + `*outDeg` 逐字节未改写。
            for (int j = 0; j < 2; ++j) {                   // 链内关节 0 / 1 = 旋转轴
                for (int comp = 0; comp < 3; ++comp) {
                    for (int bi = 0; bi < 3; ++bi) {
                        XnKinChain ch = machInfo.chain;
                        if (comp == 0) { ch.joints[j].dir.x = bad[bi].value; }
                        if (comp == 1) { ch.joints[j].dir.y = bad[bi].value; }
                        if (comp == 2) { ch.joints[j].dir.z = bad[bi].value; }
                        double d2 = 0.0;
                        FillSentinel(&d2, sizeof(d2));
                        XN_CHECK_STATUS_EQ(XnSingular_Distance(&ch, &ax, &d2),
                                           XN_BAD_PARAM);
                        XN_CHECK_TRUE(AllSentinel(&d2, sizeof(d2)));
                    }
                }
            }
            // ⑬c′ **反向判据（不误拒）**：**平移关节**的 `dir`（链内关节 2..4）
            // 本入口**不读**（只取旋转关节的零位轴）⇒ 非有限值**不判**。
            for (int bi = 0; bi < 3; ++bi) {
                XnKinChain ch = machInfo.chain;
                ch.joints[2].dir.x = bad[bi].value;
                double d3 = 0.0;
                XN_CHECK_STATUS(XnSingular_Distance(&ch, &ax, &d3));
                XN_CHECK_EQ(BitsOf(d3), static_cast<long long>(0x4056800000000000ULL));
            }

            // ⑬c″ **W210：链侧关节类型枚举的值域守卫**——`joints[j].type` 是
            // **公共结构 `XnJoint` 的字段**、宿主**可写**（本入口的链由**调用方**
            // 给出 ⇒ "建机期已校验"对它**不成立**）⇒ 域外取值**一读即 UB**
            // （D-109 ③）⇒ 入口必须**按位取值**并判域。
            //
            // **注入手法**：**按位**写 99 / -1（**不写** `= 99`——把越界整数转成
            // 枚举**本身就是第二处 UB**，D-109 ③）⇒ 造得出"货真价实的域外枚举
            // 对象"。**两个字节图样**：99（超上界）与 -1（低于下界）⇒ 覆盖值域
            // 守卫的**两侧**比较。
            {
                const int32_t kOutOfRange[2] = { 99, -1 };   // 不在 XnJointType 值域内
                for (int oi = 0; oi < 2; ++oi) {
                    for (int j = 0; j < 2; ++j) {           // 旋转关节 0 / 1
                        XnKinChain ch = machInfo.chain;
                        memcpy(&ch.joints[j].type, &kOutOfRange[oi],
                               sizeof(kOutOfRange[oi]));
                        double d4 = 0.0;
                        FillSentinel(&d4, sizeof(d4));
                        const XnStatus st4 = XnSingular_Distance(&ch, &ax, &d4);
                        XN_CHECK_STATUS_EQ(st4, XN_BAD_PARAM);
                        XN_CHECK_TRUE(AllSentinel(&d4, sizeof(d4)));
                        XN_NOTE("W210 XnSingular_Distance：joints[%d].type 域外(%d) ⇒ "
                                "rc=%d（XN_BAD_PARAM=%d）；*outDeg 哨兵未改写=%s",
                                j, kOutOfRange[oi], static_cast<int>(st4),
                                static_cast<int>(XN_BAD_PARAM),
                                AllSentinel(&d4, sizeof(d4)) ? "是" : "否");
                    }
                }
            }
        }
    }

    // ═══ ⑭ W89：七个 `XnIk_Rot*` 旋转核的非有限守卫（共用前置一处覆盖七核）══
    //
    // **为什么这条要单独钉**——七个核**自身没有非有限守卫**：`ctx` 在树内由
    // `MakeSolveCtx` 从**机床链**拷贝而来（建机期已逐字段校验）⇒ 树内无危害；
    // 但它们是**公共导出入口** ⇒ 宿主可直调 ⇒ 可喂 NaN。
    // **改前实测（W89 离屏探针）**：`ctx->target.x = NaN` ⇒ 返回 `XN_OK`、
    // `out->status = XN_IK_OK`、`out->angle[0][0]` = NaN（0x7ff8000000000000）
    // ⇒ **报"成功"却给出 NaN 角**（D-98：漏报 = 过切）⇒ **假安全**；
    // `ctx->rot[0].dir.x = NaN` ⇒ 同；`ctx->rot[1].dir.z = +Inf` ⇒
    // `out->status = XN_IK_AXIS_LOCKED`（**误报**轴锁死）+ 角 = −NaN。
    // **处置**：非有限 ⇒ `XN_BAD_PARAM`，**置于任何落笔之前** ⇒ `out` 逐字节
    // 未改写（哨兵实测）；**不读 ⇒ 不判**（反向判据见 ⑭c）。
    {
        // ⑭a **合法路径逐位不变**（D-93：旋转角经 libm asin/atan2 ⇒ 用**容差**
        // 1e-9；`n` / `status` / `lockedMask` / 第三根角（恒 0.0）⇒ **位模式**
        // 硬判据）。基线取**离屏探针实测**（改前 / 改后**逐位相同**：
        // 0x40331b4a7cff8fb6 / 0xc0379403813720c0 / 0xc0641c96b0600e09 /
        // 0xc0638d7f8fd91be8）。
        XnIkRotCtx ctxOK = ProbeRotCtx(2);
        XnIkRotBranches brOK;
        memset(&brOK, 0, sizeof(brOK));
        brOK.structSize = static_cast<int32_t>(sizeof(XnIkRotBranches));
        XN_CHECK_STATUS(XnIk_RotTableTable(&ctxOK, &brOK));
        XN_CHECK_EQ(static_cast<long long>(brOK.n), 2LL);
        XN_CHECK_EQ(static_cast<long long>(brOK.status), static_cast<long long>(XN_IK_OK));
        XN_CHECK_EQ(static_cast<long long>(brOK.lockedMask), 0LL);
        XN_CHECK_NEAR(brOK.angle[0][0], 19.106605350869096, 1e-9,
                      "TT 主支角 0：与离屏探针基线一致（libm 末位容差）");
        XN_CHECK_NEAR(brOK.angle[0][1], -23.578178478201835, 1e-9,
                      "TT 主支角 1：与离屏探针基线一致（libm 末位容差）");
        XN_CHECK_EQ(BitsOf(brOK.angle[0][2]), static_cast<long long>(0x0000000000000000ULL));
        XN_CHECK_NEAR(brOK.angle[1][0], -160.8933946491309, 1e-9,
                      "TT 补支角 0：与离屏探针基线一致（libm 末位容差）");
        XN_CHECK_NEAR(brOK.angle[1][1], -156.42182152179817, 1e-9,
                      "TT 补支角 1：与离屏探针基线一致（libm 末位容差）");
        XN_CHECK_EQ(BitsOf(brOK.angle[1][2]), static_cast<long long>(0x0000000000000000ULL));

        // ⑭b **坏值 ⇒ 拒**：六个"真读浮点"的核逐个喂非有限 ⇒ `XN_BAD_PARAM` +
        // `out` **逐字节未改写**（整块哨兵，只放行版本头）。
        struct RotKernel {
            const char* name;                                   ///< 核名（诊断披露用）
            XnStatus (*fn)(const XnIkRotCtx*, XnIkRotBranches*); ///< 核入口
            int32_t nRot;                                       ///< 该核要求的旋转关节数
        };
        const RotKernel kernels[6] = {
            { "RotTableTable", &XnIk_RotTableTable, 2 },
            { "RotTableHead",  &XnIk_RotTableHead,  2 },
            { "RotHeadTable",  &XnIk_RotHeadTable,  2 },
            { "RotHeadHead",   &XnIk_RotHeadHead,   2 },
            { "RotMillTurn",   &XnIk_RotMillTurn,   2 },
            { "RotMixed",      &XnIk_RotMixed,      3 },
        };
        for (int k = 0; k < 6; ++k) {
            for (int bi = 0; bi < 3; ++bi) {
                XnIkRotCtx ctxBad = ProbeRotCtx(kernels[k].nRot);
                ctxBad.target.x = bad[bi].value;
                XnIkRotBranches brBad;
                FillSentinel(&brBad, sizeof(brBad));
                brBad.structSize = static_cast<int32_t>(sizeof(XnIkRotBranches));
                XN_CHECK_STATUS_EQ(kernels[k].fn(&ctxBad, &brBad), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinelAfterHead(&brBad, sizeof(brBad)));
            }
        }

        // ⑭b′ **逐分量扫**（守卫机制的覆盖面）：T-T（读 `target` 三分量 +
        // `rot[0..1].dir` 各三分量）与 MIXED（再加 `rot[2].dir` 三分量）⇒
        // 每个被读槽位 × 每个非有限值 ⇒ 拒 + `out` 逐字节未改写。
        for (int which = 0; which < 2; ++which) {
            const int32_t nRot = (which == 0) ? 2 : 3;
            for (int slot = 0; slot <= nRot; ++slot) {   // 0 = target，1..nRot = rot[i].dir
                for (int comp = 0; comp < 3; ++comp) {
                    for (int bi = 0; bi < 3; ++bi) {
                        XnIkRotCtx ctxBad = ProbeRotCtx(nRot);
                        if (slot == 0) {
                            if (comp == 0) { ctxBad.target.x = bad[bi].value; }
                            if (comp == 1) { ctxBad.target.y = bad[bi].value; }
                            if (comp == 2) { ctxBad.target.z = bad[bi].value; }
                        } else {
                            if (comp == 0) { ctxBad.rot[slot - 1].dir.x = bad[bi].value; }
                            if (comp == 1) { ctxBad.rot[slot - 1].dir.y = bad[bi].value; }
                            if (comp == 2) { ctxBad.rot[slot - 1].dir.z = bad[bi].value; }
                        }
                        XnIkRotBranches brBad;
                        FillSentinel(&brBad, sizeof(brBad));
                        brBad.structSize = static_cast<int32_t>(sizeof(XnIkRotBranches));
                        const XnStatus st = (nRot == 2) ? XnIk_RotTableTable(&ctxBad, &brBad)
                                                       : XnIk_RotMixed(&ctxBad, &brBad);
                        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
                        XN_CHECK_TRUE(AllSentinelAfterHead(&brBad, sizeof(brBad)));
                    }
                }
            }
        }

        // ⑭c **反向判据（不误拒）**：
        // ① 3AXIS（`nRot = 0`）：`target` 与 `rot[0].dir` **一个都不读** ⇒ 非有限
        //    **不判** ⇒ 仍返回 `XN_OK`、候选集恒空。
        // ② 两轴构型（`nRot = 2`）：`rot[2].dir` **不被读** ⇒ 非有限 **不判**。
        // ③ `prev[]` / `tolDeg` **不被读** ⇒ 非有限 **不判**。
        // ④ 构型不符（`nRot = 1`）：两字段都不读 ⇒ 既有错误码
        //    `XN_MACH_TOPO_BAD` **一字不动**（不误报 `XN_BAD_PARAM`）。
        {
            XnIkRotCtx ctx3 = ProbeRotCtx(0);
            ctx3.target.x = std::nan("");
            ctx3.rot[0].dir.y = std::nan("");
            XnIkRotBranches br3;
            memset(&br3, 0, sizeof(br3));
            br3.structSize = static_cast<int32_t>(sizeof(XnIkRotBranches));
            XN_CHECK_STATUS(XnIk_Rot3Axis(&ctx3, &br3));
            XN_CHECK_EQ(static_cast<long long>(br3.n), 0LL);
            XN_CHECK_EQ(static_cast<long long>(br3.status), static_cast<long long>(XN_IK_OK));
        }
        for (int bi = 0; bi < 3; ++bi) {
            XnIkRotCtx ctxU = ProbeRotCtx(2);
            ctxU.rot[2].dir.x = bad[bi].value;
            XnIkRotBranches brU;
            memset(&brU, 0, sizeof(brU));
            brU.structSize = static_cast<int32_t>(sizeof(XnIkRotBranches));
            XN_CHECK_STATUS(XnIk_RotTableTable(&ctxU, &brU));
            /* **逐位**等于合法路径（不被读的槽位改了也不影响结果）。 */
            XN_CHECK_TRUE(memcmp(&brU.angle, &brOK.angle, sizeof(brU.angle)) == 0);
            XN_CHECK_EQ(static_cast<long long>(brU.n), static_cast<long long>(brOK.n));
        }
        for (int bi = 0; bi < 3; ++bi) {
            XnIkRotCtx ctxU = ProbeRotCtx(2);
            ctxU.prev[0] = bad[bi].value;
            ctxU.tolDeg = bad[bi].value;
            XnIkRotBranches brU;
            memset(&brU, 0, sizeof(brU));
            brU.structSize = static_cast<int32_t>(sizeof(XnIkRotBranches));
            XN_CHECK_STATUS(XnIk_RotTableTable(&ctxU, &brU));
            XN_CHECK_TRUE(memcmp(&brU.angle, &brOK.angle, sizeof(brU.angle)) == 0);
        }
        {
            XnIkRotCtx ctxBad = ProbeRotCtx(1);        // 构型不符
            ctxBad.target.x = std::nan("");
            XnIkRotBranches brBad;
            memset(&brBad, 0, sizeof(brBad));
            brBad.structSize = static_cast<int32_t>(sizeof(XnIkRotBranches));
            XN_CHECK_STATUS_EQ(XnIk_RotTableTable(&ctxBad, &brBad), XN_MACH_TOPO_BAD);
        }
    }

    // ═══ ⑮ W89：`XnIk_VerifyFk` 的非有限守卫（FK 往返校核）══════════════════
    //
    // **为什么这条要单独钉**——`XnIk_VerifyFk` 是本层**唯一的自检**（每个 IK 解
    // 都必须过它），但它**自身没有非有限守卫** ⇒ `vf->joints[]` / `tip` / `axis`
    // 里的 NaN 会让 `axisErr` / `posErr` 变 NaN ⇒ **调用方**的"误差 <= 容差"
    // 比较恒假 ⇒ **FK 往返校核被架空**（D-98：漏报 = 过切）⇒ **假安全**。
    // 树内虽无调用者，但它是**公共导出入口** ⇒ 宿主可直调。
    // **改前实测（W89 离屏探针）**：`vf->tip.x = NaN` ⇒ 返回 `XN_OK` 且
    // `posErr` = NaN（0x7ff8000000000000）；`vf->axis.z = NaN` ⇒ `axisErr` = NaN；
    // `vf->joints[0] = NaN` ⇒ `posErr` = NaN，而 `axisErr` 报出貌似正常的
    // 17.963860129831343°（NaN 被 FK 的 `len > kTiny` 取 +Z 兜底吞掉 ⇒
    // **连诊断位都看不见**）。
    // **处置**：非有限 ⇒ `XN_BAD_PARAM`，**失败不改写 `axisErr` / `posErr`**。
    {
        const double q5[5] = { 10.0, 15.0, 100.0, 200.0, -50.0 };
        XnVec3 tipFK;
        XnAxis axisFK;
        memset(&tipFK, 0, sizeof(tipFK));
        memset(&axisFK, 0, sizeof(axisFK));
        XN_CHECK_STATUS(XnIk_Forward(mach, q5, 5, &tipFK, &axisFK));

        // ⑮a **合法路径逐位不变**（D-93）：`XnIk_Forward` 与 `XnIk_VerifyFk`
        // 内部走**同一个** `FkChain` ⇒ 同一关节角 ⇒ **同一个 double** ⇒ 差向量
        // **精确**为零（同一个 double 自减必为 0）⇒ `posErr` 恒 +0.0 ⇒ **位
        // 模式**硬判据成立；`axisErr` 是 FK 派生量（`acos` 在 1 附近把点积的
        // 1 ULP 放大成 ~8.5e-7°）⇒ 用**容差**（1e-6°，比任何工程容差 0.01°
        // 严 4 个数量级；本工具链实测为**精确 0.0**）。
        XnIkVerify vfOK;
        memset(&vfOK, 0, sizeof(vfOK));
        vfOK.structSize = static_cast<int32_t>(sizeof(XnIkVerify));
        vfOK.nJoints = 5;
        for (int j = 0; j < 5; ++j) {
            vfOK.joints[j] = q5[j];
        }
        vfOK.tip = tipFK;
        vfOK.axis = axisFK;
        XN_CHECK_STATUS(XnIk_VerifyFk(mach, &vfOK));
        XN_CHECK_EQ(BitsOf(vfOK.posErr), static_cast<long long>(0x0000000000000000ULL));
        XN_CHECK_NEAR(vfOK.axisErr, 0.0, 1e-6,
                      "FK 往返校核：刀轴夹角误差与离屏探针基线一致（0°）");

        // ⑮b **坏值 ⇒ 拒**：`joints[0..4]`（**被读**槽位）/ `tip` 三分量 /
        // `axis` 三分量逐个喂非有限 ⇒ `XN_BAD_PARAM` + `axisErr` / `posErr`
        // **未被改写**（哨兵 12345.0 / −6789.0 的位模式）。
        for (int slot = 0; slot < 5; ++slot) {
            for (int bi = 0; bi < 3; ++bi) {
                XnIkVerify vfBad = vfOK;
                vfBad.joints[slot] = bad[bi].value;
                vfBad.axisErr = 12345.0;
                vfBad.posErr = -6789.0;
                XN_CHECK_STATUS_EQ(XnIk_VerifyFk(mach, &vfBad), XN_BAD_PARAM);
                XN_CHECK_EQ(BitsOf(vfBad.axisErr), BitsOf(12345.0));
                XN_CHECK_EQ(BitsOf(vfBad.posErr), BitsOf(-6789.0));
            }
        }
        for (int comp = 0; comp < 3; ++comp) {
            for (int bi = 0; bi < 3; ++bi) {
                XnIkVerify vfBad = vfOK;
                if (comp == 0) { vfBad.tip.x = bad[bi].value; }
                if (comp == 1) { vfBad.tip.y = bad[bi].value; }
                if (comp == 2) { vfBad.tip.z = bad[bi].value; }
                vfBad.axisErr = 12345.0;
                vfBad.posErr = -6789.0;
                XN_CHECK_STATUS_EQ(XnIk_VerifyFk(mach, &vfBad), XN_BAD_PARAM);
                XN_CHECK_EQ(BitsOf(vfBad.axisErr), BitsOf(12345.0));
                XN_CHECK_EQ(BitsOf(vfBad.posErr), BitsOf(-6789.0));
            }
        }
        for (int comp = 0; comp < 3; ++comp) {
            for (int bi = 0; bi < 3; ++bi) {
                XnIkVerify vfBad = vfOK;
                if (comp == 0) { vfBad.axis.x = bad[bi].value; }
                if (comp == 1) { vfBad.axis.y = bad[bi].value; }
                if (comp == 2) { vfBad.axis.z = bad[bi].value; }
                vfBad.axisErr = 12345.0;
                vfBad.posErr = -6789.0;
                XN_CHECK_STATUS_EQ(XnIk_VerifyFk(mach, &vfBad), XN_BAD_PARAM);
                XN_CHECK_EQ(BitsOf(vfBad.axisErr), BitsOf(12345.0));
                XN_CHECK_EQ(BitsOf(vfBad.posErr), BitsOf(-6789.0));
            }
        }

        // ⑮c **反向判据（不误拒）**：`joints[5]`（`nJoints = 5` ⇒ **不被读**）
        // 里的非有限值**不判** ⇒ 仍返回 `XN_OK`，且两个误差**逐位不变**。
        for (int bi = 0; bi < 3; ++bi) {
            XnIkVerify vfOk = vfOK;
            vfOk.joints[5] = bad[bi].value;
            XN_CHECK_STATUS(XnIk_VerifyFk(mach, &vfOk));
            XN_CHECK_EQ(BitsOf(vfOk.axisErr), BitsOf(vfOK.axisErr));
            XN_CHECK_EQ(BitsOf(vfOk.posErr), BitsOf(vfOK.posErr));
        }
    }

    // ═══ ⑯ W96：`XnIkXf.part.z` 三分量 + `XnIkStation.part.z` 的 NA 口径 ═════
    //
    // **本段钉住两件事**（第三类浮点入参审计 · W96 批的 21 键之 9 条）：
    // ① `XnIkXf_ApplyPoint` / `XnIkXf_ApplyAxis` 的 **`part.z` 三分量**
    //    （`XnFrame.z` 是 `XnAxis`＝`XnVec3` 的**类型别名** ⇒ 三个 double）：
    //    既有守卫 `sXfFinite` → `sFrameFinite` 覆盖 `part` 帧的**十二个**分量
    //    （origin / z / x / y 各三分量）⇒ 非有限 ⇒ `XN_BAD_PARAM`，且**失败路径
    //    不改写调用方出参**（哨兵逐字节未改写）。**为什么单列**：既有段 ⑧/⑨
    //    只喂了 `part.origin.x` 与 `wcs.frame.z.x` ⇒ `part.z.*` 的**逐分量**
    //    路径此前**没有断言**（守卫在，但没被钉住）。
    // ② `XnIkXf_SelectStation` 的 `XnIkStation.part.z` 三分量：**NA（不适用）**
    //    ——本入口**不读**任何浮点（只做序号越界校核 + 回传 `&list[seq]` 的**借用
    //    视图**）⇒ 按 D-94 口径「**不读 ⇒ 不判**」**不做**跨域非有限校验（那属
    //    **过度校验**）。**反向判据（钉住"确实不读"）**：把 `part.z` 的分量喂成
    //    NaN / ±Inf ⇒ 仍返回 `XN_OK`、仍回传**同一借用视图**、且**调用方数组逐
    //    字节未被改写** ⇒ 若日后有人给本入口加一个"看起来很负责"的非有限守卫，
    //    这条断言会立刻变红 ⇒ **处置口径不会被人悄悄改掉**。
    {
        const XnIkXf xfLegal = BaseXf();
        const XnVec3 pWork = XnVec3{ 10.0, 20.0, 30.0 };
        const XnAxis aWork = XnVec3{ 0.0, 0.0, 1.0 };

        /* ⑯a `part.z` 三分量逐个取非有限值 ⇒ 拒 + 出参哨兵未改写。 */
        for (int comp = 0; comp < 3; ++comp) {
            for (int b = 0; b < 3; ++b) {
                XnIkXf bx = xfLegal;
                if (comp == 0) { bx.part.z.x = bad[b].value; }
                if (comp == 1) { bx.part.z.y = bad[b].value; }
                if (comp == 2) { bx.part.z.z = bad[b].value; }

                XnVec3 pm;
                FillSentinel(&pm, sizeof(pm));
                XN_CHECK_STATUS_EQ(XnIkXf_ApplyPoint(&bx, &pWork, &pm), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(&pm, sizeof(pm)));

                XnAxis am;
                FillSentinel(&am, sizeof(am));
                XN_CHECK_STATUS_EQ(XnIkXf_ApplyAxis(&bx, &aWork, &am), XN_BAD_PARAM);
                XN_CHECK_TRUE(AllSentinel(&am, sizeof(am)));
            }
        }

        /* ⑯b `XnIkXf_SelectStation`：**不读** ⇒ 不拒（NA 的反向判据）。 */
        for (int comp = 0; comp < 3; ++comp) {
            for (int b = 0; b < 3; ++b) {
                XnIkStation list[2];
                memset(list, 0, sizeof(list));
                list[0].structSize = static_cast<int32_t>(sizeof(XnIkStation));
                list[0].seq = 0;
                list[1].structSize = static_cast<int32_t>(sizeof(XnIkStation));
                list[1].seq = 1;
                list[1].part = BaseFrame();
                list[1].wcs.frame = BaseFrame();
                if (comp == 0) { list[1].part.z.x = bad[b].value; }
                if (comp == 1) { list[1].part.z.y = bad[b].value; }
                if (comp == 2) { list[1].part.z.z = bad[b].value; }
                XnIkStation snapshot[2];
                memcpy(snapshot, list, sizeof(list));

                const XnIkStation* view = nullptr;
                XN_CHECK_STATUS(XnIkXf_SelectStation(list, 2, 1, &view));
                XN_CHECK_TRUE(view == &list[1]);                         // 同一借用视图
                XN_CHECK_TRUE(memcmp(snapshot, list, sizeof(list)) == 0); // 调用方数组未被改写
            }
        }
    }

    // ═══ ⑰ D-135：`XnIkXf_ComposeStation`（换面 / 换装夹的变换接通）════════════
    //
    // **本段钉住四件事**：① 站位自带的 `wcs` / `part` **真的**进了复合变换
    // （此前全树**无消费点** ⇒ 换面安装位姿**不可表达**）；② `out->station` 填
    // 工位号（**逐刀位**的工位归属仍属 0.2.0）；③ **变换真的生效**——站位安装系
    // 的原点平移 ⇒ 机床系点随之平移 ⇒ 不是"填了字段却没人用"；④ 非有限 ⇒ 拒 +
    // 出参哨兵未改写，`structSize` 不符 ⇒ 拒（版本化结构体惯例）。
    {
        XnIkStation st;
        memset(&st, 0, sizeof(st));
        st.structSize = static_cast<int32_t>(sizeof(XnIkStation));
        st.seq = 3;
        st.part = BaseFrame();
        st.wcs.frame = BaseFrame();
        st.wcs.shift[0] = 5.0;

        XnIkXf xf;
        memset(&xf, 0, sizeof(xf));
        xf.structSize = static_cast<int32_t>(sizeof(XnIkXf));

        /* ⑰a 合成成功 ⇒ 工位号 + 两个坐标系**逐字节**落进出参。 */
        XN_CHECK_STATUS(XnIkXf_ComposeStation(&st, &xf));
        XN_CHECK_EQ(xf.station, 3);
        XN_CHECK_TRUE(memcmp(&xf.part, &st.part, sizeof(st.part)) == 0);
        XN_CHECK_TRUE(memcmp(&xf.wcs, &st.wcs, sizeof(st.wcs)) == 0);

        /* ⑰b **变换真的生效**：工位 `wcs.shift.x = 5` ⇒ 机床系 X 平移 5；
         *     工位 `part.origin.x = 10` ⇒ 再平移 10（安装系真的被消费）。 */
        const XnVec3 pWork = XnVec3{ 1.0, 2.0, 3.0 };
        XnVec3 pMachine;
        XN_CHECK_STATUS(XnIkXf_ApplyPoint(&xf, &pWork, &pMachine));
        XN_CHECK_NEAR(pMachine.x, 6.0, 1e-12, "工位 wcs.shift.x = 5 ⇒ 机床系 X 平移 5");
        XN_CHECK_NEAR(pMachine.y, 2.0, 1e-12, "Y 不受平移影响");
        XN_CHECK_NEAR(pMachine.z, 3.0, 1e-12, "Z 不受平移影响");

        XnIkStation stShift = st;
        stShift.part.origin = XnVec3{ 10.0, 0.0, 0.0 };
        XnIkXf xfShift;
        memset(&xfShift, 0, sizeof(xfShift));
        xfShift.structSize = static_cast<int32_t>(sizeof(XnIkXf));
        XN_CHECK_STATUS(XnIkXf_ComposeStation(&stShift, &xfShift));
        XnVec3 pMachine2;
        XN_CHECK_STATUS(XnIkXf_ApplyPoint(&xfShift, &pWork, &pMachine2));
        XN_CHECK_NEAR(pMachine2.x, 16.0, 1e-12,
                      "工位安装系原点 x = 10 ⇒ 机床系 X 再平移 10（安装系被消费）");

        /* ⑰c 非有限 ⇒ 拒 + 出参哨兵未改写（工位的 `part` / `wcs` 都会被原样转发）。 */
        for (int b = 0; b < 3; ++b) {
            XnIkStation badSt = st;
            badSt.part.origin.x = bad[b].value;
            XnIkXf bx;
            FillSentinel(&bx, sizeof(bx));
            bx.structSize = static_cast<int32_t>(sizeof(XnIkXf));   // 头部须正确
            XN_CHECK_STATUS_EQ(XnIkXf_ComposeStation(&badSt, &bx), XN_BAD_PARAM);
            XN_CHECK_TRUE(AllSentinelAfterHead(&bx, sizeof(bx)));

            XnIkStation badSt2 = st;
            badSt2.wcs.rotary = bad[b].value;
            XnIkXf bx2;
            FillSentinel(&bx2, sizeof(bx2));
            bx2.structSize = static_cast<int32_t>(sizeof(XnIkXf));
            XN_CHECK_STATUS_EQ(XnIkXf_ComposeStation(&badSt2, &bx2), XN_BAD_PARAM);
            XN_CHECK_TRUE(AllSentinelAfterHead(&bx2, sizeof(bx2)));
        }

        /* ⑰d 版本化结构体：`structSize` 不符 ⇒ 拒（**不静默重解释**）。 */
        XnIkStation badSize = st;
        badSize.structSize = static_cast<int32_t>(sizeof(XnIkStation)) + 4;
        XnIkXf bx3;
        memset(&bx3, 0, sizeof(bx3));
        bx3.structSize = static_cast<int32_t>(sizeof(XnIkXf));
        XN_CHECK_STATUS_EQ(XnIkXf_ComposeStation(&badSize, &bx3), XN_BAD_PARAM);

        XnIkXf bx4;
        memset(&bx4, 0, sizeof(bx4));
        bx4.structSize = static_cast<int32_t>(sizeof(XnIkXf)) - 4;
        XN_CHECK_STATUS_EQ(XnIkXf_ComposeStation(&st, &bx4), XN_BAD_PARAM);
    }

    // ═══ ⑱ W104（0.2.0 清单第 6 项 · **IK 侧**）：`XnIkXf_SelectStation` 版本头 ═══
    //
    // **本段钉住三件事**（0.2.0 清单第 6 项 · IK 侧：版本化结构体的 `structSize`
    // 校验口径**按族统一**——同族的 `XnIkXf_Compose` / `XnIkXf_SolveMove` /
    // `XnIkXf_SolvePath` **都**校，唯独 `XnIkXf_SelectStation` 此前**不校** ⇒
    // 同族口径不一致 ⇒ 统一到"**校**"）：
    // ① **版本头不符 ⇒ 拒**：`list[seq].structSize != sizeof(XnIkStation)` ⇒
    //    `XN_BAD_PARAM`，且 `*out` **逐字节未改写**（哨兵 ⇒ 出参**未被落笔**）。
    //    出参是**指针** ⇒ 哨兵取一个**合法**的指向（指向本地工位），断言其
    //    **指针字节**逐字节未变（`memcmp`）且仍指向同一目标（避免造非法指针值）。
    // ② **合法路径行为逐位不变**：`out` 仍指向 `&list[seq]` 的**同一借用视图**，
    //    调用方数组**逐字节未被改写**。
    // ③ **反向判据**：**未被访问**的元素的版本头不符 ⇒ **不拒**（本入口**不读**
    //    它 ⇒ 按 D-94 的 `NA` 口径「**不读 ⇒ 不判**」**不扫全数组**——扫全数组
    //    属**过度校验** ⇒ 会误拒合法调用方）。
    {
        const int32_t kSize = static_cast<int32_t>(sizeof(XnIkStation));

        XnIkStation list[2];
        memset(list, 0, sizeof(list));
        list[0].structSize = kSize;
        list[0].seq = 0;
        list[1].structSize = kSize;
        list[1].seq = 1;

        /* ⑱① 版本头不符 ⇒ 拒 + `*out` 逐字节未改写（哨兵）。
         *     三个变体：**未预置**（0）/ **偏大**（+4）/ **偏小**（−4）
         *     ⇒ 一律**不静默按旧布局解释**。 */
        XnIkStation sentinelTarget;
        memset(&sentinelTarget, 0, sizeof(sentinelTarget));
        sentinelTarget.structSize = kSize;

        for (int variant = 0; variant < 3; ++variant) {
            XnIkStation bad[2];
            memset(bad, 0, sizeof(bad));
            bad[0].structSize = kSize;
            bad[0].seq = 0;
            bad[1].structSize = kSize;
            bad[1].seq = 1;
            if (variant == 0) { bad[1].structSize = 0; }          // 未预置
            if (variant == 1) { bad[1].structSize = kSize + 4; }  // 偏大
            if (variant == 2) { bad[1].structSize = kSize - 4; }  // 偏小

            const XnIkStation* view = &sentinelTarget;
            const XnIkStation* viewSnapshot = view;
            XN_CHECK_STATUS_EQ(XnIkXf_SelectStation(bad, 2, 1, &view), XN_BAD_PARAM);
            XN_CHECK_EQ(memcmp(&view, &viewSnapshot, sizeof(view)), 0); // 逐字节未改写
            XN_CHECK_TRUE(view == &sentinelTarget);                      // 仍指向哨兵目标
        }

        /* ⑱② 合法路径 ⇒ 仍回传 `&list[seq]` 的**同一借用视图**，
         *     调用方数组**逐字节未被改写**（行为逐位不变）。 */
        {
            XnIkStation snapshot[2];
            memcpy(snapshot, list, sizeof(list));
            const XnIkStation* view = nullptr;
            XN_CHECK_STATUS(XnIkXf_SelectStation(list, 2, 1, &view));
            XN_CHECK_TRUE(view == &list[1]);                            // 同一借用视图
            XN_CHECK_EQ(memcmp(snapshot, list, sizeof(list)), 0);       // 数组未被改写
        }

        /* ⑱③ **反向判据**：**未被访问**的 `list[0]` 版本头不符 ⇒ **不拒**
         *     （本入口只读 `list[seq]` ⇒ 不扫全数组 ⇒ 不误拒合法调用方）。 */
        {
            XnIkStation mixed[2];
            memset(mixed, 0, sizeof(mixed));
            mixed[0].structSize = kSize + 4;   // 不符（但**不被访问**）
            mixed[0].seq = 0;
            mixed[1].structSize = kSize;        // 正确（被访问）
            mixed[1].seq = 1;

            const XnIkStation* view = nullptr;
            XN_CHECK_STATUS(XnIkXf_SelectStation(mixed, 2, 1, &view));
            XN_CHECK_TRUE(view == &mixed[1]);
        }
    }

    // ═══ ⑲ W111 / D-149（0.2.0 清单第 8 项后半）：逐刀位工位号 `station` ═══
    //
    // **本段钉住"逐刀位工位归属"**（D-149：`XnIkMoveSolve` **末尾追加** `station`，
    // 偏移 112、尺寸 120、对齐仍 8）。**语义**（`XnIkXf_SolvePath` 批量解算）：
    // 按 IR 的 `XN_LINK_STATION` 标记、**按索引升序**遍历 ⇒ **标记本身属于新
    // 工位**（先递增再取用）⇒ 标记**之前**的刀位为 **-1**（"无工位信息"，
    // **不是 0**）、**标记及其后**为该工位号（0 起）。
    //
    // **本段钉住六件事**：
    // ① **0 个标记** ⇒ 全部 -1；
    // ② **1 个标记** ⇒ 序列**精确等于** {-1,-1,0,0,0,0}；
    // ③ **2 个标记** ⇒ 序列**精确等于** {-1,0,0,0,1,1}；
    // ④ **单点入口** `XnIkXf_SolveMove` ⇒ 恒 -1（**无刀路上下文** ⇒ 不适用；
    //    即使该 Move **自带** `XN_LINK_STATION` 标记也**不**据其自增）；
    // ⑤ **重解幂等**：同一刀路解两次 ⇒ `station` 序列**逐位相同**（P6）；
    // ⑥ **既有解算结果逐位不变**：加 `station` 字段**不得**改变 `tip`/`axis`/
    //    `joints`/状态/统计 ⇒ 三种布局的刀位（`pt`/`axis`）**完全相同**、唯一
    //    变量是 `link` ⇒ 带标记与不带标记解出的数值必须**逐位相同**。
    {
        XnArena* arena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));

        const int32_t kN = 6;                                  // 三种布局**同一**刀位数
        // 标记下标（-1 = 该处无标记）：{0 个标记} / {1 个标记} / {2 个标记}。
        const int32_t kMark[3][2] = {
            { -1, -1 },
            {  2, -1 },
            {  1,  4 }
        };
        // 逐刀位工位号的**精确**期望序列（0 起 = 第 1 个标记所开启的工位）。
        const int32_t kExpect[3][6] = {
            { -1, -1, -1, -1, -1, -1 },
            { -1, -1,  0,  0,  0,  0 },
            { -1,  0,  0,  0,  1,  1 }
        };

        XnIkMoveSolve base[6];                                 // ⑲⑥ 的对照基线（无标记）
        XnIkPathStat baseStat;
        memset(base, 0, sizeof(base));
        memset(&baseStat, 0, sizeof(baseStat));
        baseStat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
        const XnIkOpts opts = BaseIkOpts();

        for (int32_t c = 0; c < 3; ++c) {
            /* 造刀路：刀位由 FK 反推 ⇒ **可达**（非手工编造坐标）；三种布局的
             * `pt`/`axis` **完全相同** ⇒ 唯一变量是 `link`。 */
            XnToolpath* tp = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
            XN_REQUIRE_TRUE(tp != nullptr);
            for (int32_t i = 0; i < kN; ++i) {
                XnVec3 tip;
                XnAxis axis;
                MakeReachablePose(mach, i, &tip, &axis);
                XnMove mv = MakeFeedMove(tip, axis);
                if (i == kMark[c][0] || i == kMark[c][1]) {
                    mv.link = XN_LINK_STATION;                 // 换面/换装夹的**段级**标记
                }
                XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));
            }
            XN_CHECK_EQ(XnToolpath_Count(tp), kN);

            XnIkMoveSolve det[6];
            memset(det, 0, sizeof(det));
            for (int32_t i = 0; i < kN; ++i) {
                det[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
            }
            XnIkPathStat stat;
            memset(&stat, 0, sizeof(stat));
            stat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
            XnIkPathReq req;
            memset(&req, 0, sizeof(req));
            req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
            req.cap = kN;
            req.out = det;
            req.stat = &stat;

            XN_CHECK_STATUS(XnIkXf_SolvePath(mach, tp, &opts, &req));
            XN_CHECK_EQ(req.nOut, kN);
            XN_CHECK_EQ(stat.nBad, 0);
            XN_CHECK_EQ(stat.nOk, kN);

            /* ⑲①–③ 逐刀位工位号序列**精确等于**预期（0 / 1 / 2 个标记 + 无标记）。 */
            for (int32_t i = 0; i < kN; ++i) {
                XN_CHECK_EQ(det[i].station, kExpect[c][i]);
            }

            /* ⑲⑤ **重解幂等**：同一刀路再解一次 ⇒ `station` 序列**逐位相同**
             * （P6 确定性：同一刀路两次解算的工位序列必须一致）。 */
            XnIkMoveSolve det2[6];
            memset(det2, 0, sizeof(det2));
            for (int32_t i = 0; i < kN; ++i) {
                det2[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
            }
            XnIkPathStat stat2;
            memset(&stat2, 0, sizeof(stat2));
            stat2.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
            XnIkPathReq req2;
            memset(&req2, 0, sizeof(req2));
            req2.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
            req2.cap = kN;
            req2.out = det2;
            req2.stat = &stat2;
            XN_CHECK_STATUS(XnIkXf_SolvePath(mach, tp, &opts, &req2));
            for (int32_t i = 0; i < kN; ++i) {
                XN_CHECK_EQ(det2[i].station, det[i].station);
            }

            /* ⑲⑥ 加 `station` 字段**不得**改变既有数值：`tip`/`axis`/`joints`/
             * 状态/统计与**无标记**基线**逐位相同**（`link` 不参与运动学）。 */
            if (c == 0) {
                memcpy(base, det, sizeof(base));
                memcpy(&baseStat, &stat, sizeof(stat));
            } else {
                for (int32_t i = 0; i < kN; ++i) {
                    XN_CHECK_TRUE(memcmp(&base[i].tip, &det[i].tip, sizeof(det[i].tip)) == 0);
                    XN_CHECK_TRUE(memcmp(&base[i].axis, &det[i].axis, sizeof(det[i].axis)) == 0);
                    XN_CHECK_TRUE(memcmp(base[i].joints, det[i].joints,
                                         sizeof(det[i].joints)) == 0);
                    XN_CHECK_EQ(base[i].status, det[i].status);
                    XN_CHECK_EQ(base[i].lockedMask, det[i].lockedMask);
                    XN_CHECK_EQ(base[i].nJoints, det[i].nJoints);
                }
                XN_CHECK_TRUE(memcmp(&baseStat, &stat, sizeof(stat)) == 0);
            }
        }

        /* ⑲④ 单点入口 `XnIkXf_SolveMove` ⇒ 恒 -1（**无刀路上下文** ⇒ 不适用）。
         *   第二段：Move **自带** `XN_LINK_STATION` 标记 ⇒ **仍**为 -1
         *   （本入口**不读** `link` ⇒ 不得据其自增）。 */
        {
            const XnMove mv = MakeFeedMove(XnVec3{ 10.0, 20.0, 30.0 }, XnVec3{ 0.0, 0.0, 1.0 });
            XnIkMoveSolve ms;
            memset(&ms, 0, sizeof(ms));
            ms.structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
            XN_CHECK_STATUS(XnIkXf_SolveMove(mach, &mv, &opts, &ms));
            XN_CHECK_EQ(ms.station, -1);

            XnMove mvSt = mv;
            mvSt.link = XN_LINK_STATION;
            XnIkMoveSolve msSt;
            memset(&msSt, 0, sizeof(msSt));
            msSt.structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
            XN_CHECK_STATUS(XnIkXf_SolveMove(mach, &mvSt, &opts, &msSt));
            XN_CHECK_EQ(msSt.station, -1);
        }

        XnArena_Destroy(arena);
    }

    // ═══ ⑳ W126 / D-161 ①：批量路径的**逐元素版本头**校核 ═════════════════
    //
    // **缺陷（真实越界写 / UB）**：W111 在 `XnIkMoveSolve` **末尾追加** `station`
    // ⇒ `sizeof` 112 → 120（偏移 112、对齐仍 8）。`SolvePathCore`
    // （`src/IK/Inverse.cpp`）回填明细时**只写不校**每元素的 `structSize`、并
    // **以新步长 120** 寻址 ⇒ **旧调用方**（按 112 B/元素分配数组）被**越界
    // 写**（ASan 实测：`heap-buffer-overflow, WRITE of size 4`，一般式 `8N−8`
    // 字节越界）。**单点路径**（`XnIkXf_SolveMove`，`src/IK/PostXf.cpp`）**校了**
    // `structSize` ⇒ 旧调用方在单点路径上**响亮失败**；批量路径却**静默越界**
    // ⇒ **两入口口径不一致**。
    //
    // **本段钉住四条**（判据与单点路径**同码** `XN_BAD_PARAM`）：
    //   ① 预置**旧尺寸**（112）⇒ **`XN_BAD_PARAM`**，且 `out` 数组与 `stat`
    //      出参**逐字节未改写**（**预检遍零写入**）、`req.nOut` 未改写、刀路
    //      **不被就地回填**；
    //   ② **逐元素**语义：第 0 个元素**相符**（120）、第 1 个元素**旧尺寸**
    //      （112）⇒ **仍然拒**（不是只看第 0 个）；
    //   ③ 预置 **0**（**未预置**）⇒ **正常**（引擎按当前布局代写）；
    //   ④ 预置**当前尺寸**（120）⇒ **正常**；且 ③ 与 ④ 的**解算结果逐字节
    //      相同** ⇒ 新判据**不改变**既有行为（既有调用点**逐位不变**）。
    {
        XnArena* arena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
        const int32_t kN = 4;
        for (int32_t i = 0; i < kN; ++i) {
            XnVec3 tip;
            XnAxis axis;
            MakeReachablePose(mach, i, &tip, &axis);          // 可达位姿（保证能解）
            const XnMove mv = MakeFeedMove(tip, axis);
            XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));
        }
        XN_CHECK_EQ(XnToolpath_Count(tp), kN);
        const XnIkOpts opts = BaseIkOpts();

        /* ⑳① **预置旧尺寸 112**（= W111 追加 `station` **之前**的 `sizeof`）
         *   ⇒ `XN_BAD_PARAM`（**与单点路径同码**）+ 出参**逐字节未改写**。 */
        {
            XnIkMoveSolve det[kN];
            FillSentinel(det, sizeof(det));
            for (int32_t i = 0; i < kN; ++i) {
                det[i].structSize = 112;                     // 旧布局的版本头
            }
            XnIkMoveSolve detCopy[kN];
            memcpy(detCopy, det, sizeof(det));
            XnIkPathStat stat;
            FillSentinel(&stat, sizeof(stat));
            stat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
            XnIkPathStat statCopy;
            memcpy(&statCopy, &stat, sizeof(stat));
            XnIkPathReq req;
            FillSentinel(&req, sizeof(req));
            req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
            req.cap = kN;
            req.out = det;
            req.stat = &stat;

            XN_CHECK_STATUS_EQ(XnIkXf_SolvePath(mach, tp, &opts, &req), XN_BAD_PARAM);
            /* **预检遍零写入**：`out` 数组与 `stat` 出参**逐字节未改写**。 */
            XN_CHECK_TRUE(memcmp(det, detCopy, sizeof(det)) == 0);
            XN_CHECK_TRUE(memcmp(&stat, &statCopy, sizeof(stat)) == 0);
            XN_CHECK_EQ(static_cast<long long>(req.nOut),
                        static_cast<long long>(kOutSentinelI32));
            /* 刀路**不被就地回填**（失败路径不改写调用方数据）。 */
            for (int32_t i = 0; i < kN; ++i) {
                const XnMove* mv = nullptr;
                XN_CHECK_STATUS(XnToolpath_At(tp, i, &mv));
                XN_CHECK_EQ(static_cast<long long>(mv->jointValid), 0LL);
            }
        }

        /* ⑳② **逐元素**语义：第 0 个**相符**、第 1 个**旧尺寸** ⇒ **仍然拒**
         *   （证：判据是**逐元素**的，不是只看第 0 个）。 */
        {
            XnIkMoveSolve det[kN];
            FillSentinel(det, sizeof(det));
            for (int32_t i = 0; i < kN; ++i) {
                det[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
            }
            det[1].structSize = 112;                         // 只有第 1 个是旧布局
            XnIkPathStat stat;
            memset(&stat, 0, sizeof(stat));
            stat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
            XnIkPathReq req;
            memset(&req, 0, sizeof(req));
            req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
            req.cap = kN;
            req.out = det;
            req.stat = &stat;
            XN_CHECK_STATUS_EQ(XnIkXf_SolvePath(mach, tp, &opts, &req), XN_BAD_PARAM);
            XN_CHECK_EQ(static_cast<long long>(req.nOut), 0LL);
        }

        /* ⑳③ **未预置**（`structSize == 0`）⇒ **正常**（引擎按当前布局代写）。
         *   ⑳④ **相符**（120）⇒ **正常**；且两者结果**逐字节相同**。 */
        XnIkMoveSolve detUnset[kN];                           // ⑳③ 的结果（对照）
        XnIkPathStat statUnset;
        {
            XnIkMoveSolve det[kN];
            memset(det, 0, sizeof(det));                      // `structSize` 全 0
            XnIkPathStat stat;
            memset(&stat, 0, sizeof(stat));
            stat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
            XnIkPathReq req;
            memset(&req, 0, sizeof(req));
            req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
            req.cap = kN;
            req.out = det;
            req.stat = &stat;
            XN_CHECK_STATUS(XnIkXf_SolvePath(mach, tp, &opts, &req));
            XN_CHECK_EQ(req.nOut, kN);
            XN_CHECK_EQ(stat.nOk, kN);
            XN_CHECK_EQ(stat.nBad, 0);
            for (int32_t i = 0; i < kN; ++i) {
                XN_CHECK_EQ(det[i].structSize,
                            static_cast<long long>(sizeof(XnIkMoveSolve)));
            }
            memcpy(detUnset, det, sizeof(det));
            memcpy(&statUnset, &stat, sizeof(stat));
        }
        {
            XnIkMoveSolve det[kN];
            memset(det, 0, sizeof(det));
            for (int32_t i = 0; i < kN; ++i) {
                det[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
            }
            XnIkPathStat stat;
            memset(&stat, 0, sizeof(stat));
            stat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
            XnIkPathReq req;
            memset(&req, 0, sizeof(req));
            req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
            req.cap = kN;
            req.out = det;
            req.stat = &stat;
            XN_CHECK_STATUS(XnIkXf_SolvePath(mach, tp, &opts, &req));
            XN_CHECK_EQ(req.nOut, kN);
            XN_CHECK_EQ(stat.nOk, kN);
            /* ⑳④ **未预置**与**相符**两条路径的解算结果**逐字节相同**
             *   ⇒ 新判据**不改变**既有行为（既有调用点**逐位不变**）。 */
            XN_CHECK_TRUE(memcmp(det, detUnset, sizeof(det)) == 0);
            XN_CHECK_TRUE(memcmp(&stat, &statUnset, sizeof(stat)) == 0);
        }

        XnArena_Destroy(arena);
    }

    /* 覆盖矩阵如实披露（非有限样例 = %s / %s / %s；11 入口 × 各浮点槽位）。 */
    XN_NOTE("D-88/D-94 非有限入参矩阵：%s / %s / %s", bad[0].name, bad[1].name, bad[2].name);
    XN_NOTE("W81 P0：刀尖/刀轴三分量守卫（XnSingular_Detect / XnIk_Solve / "
            "XnIk_SolveDetail / XnIk_SolveIncremental）已补，12 键");
    XN_NOTE("W86 P0：XnIk_LinSolve（ctx + 链）与 XnSingular_Distance（链侧 dir）"
            "的非有限守卫已补，出参哨兵未改写");
    XN_NOTE("W89 P0：七个 XnIk_Rot* 核（共用前置一处覆盖）与 XnIk_VerifyFk 的"
            "非有限守卫已补，出参哨兵未改写");
    XN_NOTE("W96：第三类浮点入参审计 21 键逐条核完（12 条 PRE-EXISTING 刀尖/刀轴"
            "三分量 + 6 条 PRE-EXISTING part.z 三分量 + 3 条 NA SelectStation 不读）；"
            "本段新增 part.z 逐分量断言与 SelectStation 的 NA 反向判据");
    XN_NOTE("D-135：新增 XnIkXf_ComposeStation（换面/换装夹的变换接通）——站位的 "
            "wcs/part 首次有消费点；本段钉住工位号落位、坐标系逐字节转发、"
            "变换真的生效（非有限 ⇒ 拒 + 出参哨兵未改写）");
    XN_NOTE("W104（0.2.0 清单第 6 项 · IK 侧）：XnIkXf_SelectStation 新增校核 "
            "list[seq].structSize（只校被访问的那一个）——版本头不符 ⇒ XN_BAD_PARAM "
            "+ *out 逐字节未改写；合法路径仍回传同一借用视图；未被访问的元素版本头 "
            "不符 ⇒ 不拒");
    XN_NOTE("W111 / D-149（0.2.0 清单第 8 项后半）：逐刀位工位号 XnIkMoveSolve.station "
            "——批量解算按 XN_LINK_STATION 标记回填（标记本身属新工位；标记之前为 -1；"
            "无标记全为 -1）；单点入口恒 -1；重解幂等；加字段不改变既有数值");
    XN_NOTE("W126 / D-161 ①：批量路径的逐元素版本头校核——预置旧尺寸 112 ⇒ "
            "XN_BAD_PARAM（与单点路径同码）+ out 数组与 stat 出参逐字节未改写"
            "（预检遍零写入）+ 刀路不被就地回填；逐元素语义（第 0 个相符、第 1 个"
            "旧尺寸 ⇒ 仍拒）；未预置（0）⇒ 沿用现状；相符（120）⇒ 正常；"
            "未预置与相符两条路径的解算结果逐字节相同");
}

// ═══════════════════════════════════════════════════════════════════════════
//  W205（D-ω1 ＋ D-ω2）：增量路径的**旋转步**契约
// ═══════════════════════════════════════════════════════════════════════════
//
//  **被钉住的缺陷**（事实源：`build/wave/w202/w202_incremental_contract.md`
//  §2.4；D-212 ② 第一步）：增量入口 `XnIk_SolveIncremental` 的旋转步
//  ① **D-ω1 伪逆漏乘 `Aᵀ`**——实现算的是 `(AᵀA+λI)⁻¹·ω`，而《09 篇》§9.3 与
//     实现自己的注释都写 `A⁺ = (AᵀA+λI)⁻¹·Aᵀ` ⇒ 把 ω 的**笛卡尔分量**当成
//     **关节坐标** ⇒ 旋转增量投到**错误的关节**；
//  ② **D-ω2 弧度当度**——`LogMap` 的 ω 是**弧度**、关节角是**度** ⇒ 增量小了
//     **57.29578 倍**（＝180/π；与《09 篇》§4.6 MIXED 闭式解曾有的 D1 同型）。
//  ⇒ 两者合起来 ⇒ 旋转步**几乎不动**（报出的刀轴误差 ≈ 完整残余）⇒ 真实运动下
//  **200/200 全部回退**到直接解 ⇒ 公共头承诺的「仅供交互预览」**悬空**。
//
//  **本段钉住三件事**（只用**公共 API**；期望位姿由**公开 FK** 生成 ⇒ 不手工编造）：
//  ① **关节归属**：残余旋转绕 **joint1**（X 轴）⇒ 增量必须落在 **joint1**，
//     且 **joint0**（Y 轴）必须**分毫不动**（旧实现恰好相反）。
//  ② **量纲比**：需要的转角 ÷ 实际施加的转角 ＝ **1.0**（旧实现是 57.29578）。
//  ③ **结果自洽**：增量解过**公开** `XnIk_VerifyFk` 的 FK 往返校核。
//
//  **判红（纯净实现 ＋ 本段断言）**：旧实现里 ① 两项都错、② 的比值是 57.29578、
//  ③ 的刀轴误差 ≈ 完整残余 ⇒ **本段在旧实现上判红**。
void RunIncrementalRotationStep(XnTestPartition& fx)
{
    XnMachineOpts m = TableTableOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    // 残余旋转 δ（度）绕 **joint1**（X 轴）。δ = 0.008 落在增量路径的"自有解
    // 区间"内（残余 <= tolDeg 默认 0.01°）⇒ **新旧实现走同一条分支** ⇒ 旧/新
    // 可直接对比（改前实测：旧实现同样落在自有解区间，报出的刀轴误差 0.008001）。
    const double kDeltaDeg = 0.008;
    const double qPrev[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    const double qTgt[6]  = { 0.0, kDeltaDeg, 0.0, 0.0, 0.0, 0.0 };

    XnVec3 tipPrev; XnAxis axPrev;
    XnVec3 tipTgt;  XnAxis axTgt;
    XN_CHECK_STATUS(XnIk_Forward(mach, qPrev, 5, &tipPrev, &axPrev));
    XN_CHECK_STATUS(XnIk_Forward(mach, qTgt, 5, &tipTgt, &axTgt));

    XnIkOpts opts = BaseIkOpts();
    for (int32_t j = 0; j < 5; ++j) { opts.prev[j] = qPrev[j]; }
    opts.nPrev = 5;

    XnIkSolveDetail inc;
    memset(&inc, 0, sizeof(inc));
    inc.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
    XN_CHECK_STATUS(XnIk_SolveIncremental(mach, &tipTgt, &axTgt, &opts, &inc));

    // ① 关节归属：增量落在 joint1（绕 X），joint0（绕 Y）不动。
    const double appliedJ0 = inc.joints[0] - qPrev[0];
    const double appliedJ1 = inc.joints[1] - qPrev[1];
    // 容差依据：伪逆的 Tikhonov 正则 λ = 1e-9 ⇒ 增量有 ~1e-9 的**相对**误差
    // （δ = 0.008 ⇒ 绝对 8e-12）⇒ 取 1e-6 相对容差（留 1000 倍余量）；旧实现
    // 的实测偏差是 0.008（相对 100%）⇒ 仍判红。
    XN_CHECK_NEAR(appliedJ1, kDeltaDeg, kDeltaDeg * 1e-6,
                  "W205/D-w1：旋转增量落在 joint1（绕 X 轴），量级 = 需要的转角"
                  "（容差：Tikhonov λ=1e-9 的相对误差 1e-9，留 1000 倍余量）");
    XN_CHECK_NEAR(appliedJ0, 0.0, 1e-12,
                  "W205/D-w1：旋转增量不得落在 joint0（绕 Y 轴）——旧实现投错关节");

    // ② 量纲比：需要的转角 ÷ 实际施加的转角 ＝ 1.0（旧实现是 57.29578 = 180/π）。
    const double residualDeg = AngleDeg(axPrev, axTgt);
    const double appliedTotal = fabs(appliedJ0) + fabs(appliedJ1);
    XN_CHECK_TRUE(appliedTotal > 0.0);
    XN_CHECK_NEAR(residualDeg / appliedTotal, 1.0, 1e-6,
                  "W205/D-w2：量纲比 = 1.0（旧实现 57.29578 = 180/π：弧度被当成度）");

    // ③ 结果自洽：用**公开** `XnIk_VerifyFk` 独立复核（不采信求解路径自报的数）。
    XnIkVerify vf;
    memset(&vf, 0, sizeof(vf));
    vf.structSize = static_cast<int32_t>(sizeof(XnIkVerify));
    vf.nJoints    = 5;
    vf.tip        = tipTgt;
    vf.axis       = axTgt;
    for (int32_t j = 0; j < 6; ++j) { vf.joints[j] = inc.joints[j]; }
    XN_CHECK_STATUS(XnIk_VerifyFk(mach, &vf));
    // 刀轴误差：旋转步真正生效 ⇒ ≈ λ 造成的 8e-12 度；旧实现 ≈ 完整残余
    // （0.008）⇒ 判红。容差 1e-8 度（相对 1e-6）。
    XN_CHECK_TRUE(vf.axisErr <= 1e-8);
    // 位置误差：平移步是**精确线性解** ⇒ 两边都 ≈ 0（这一条是**守护**，不是判红点；
    // 它防的是"补校核时把位置判据写错"）。
    XN_CHECK_TRUE(vf.posErr <= 1e-6);
}

// ═══════════════════════════════════════════════════════════════════════════
//  W205（D-ω3）：增量路径的**关节行程**契约（**回归契约**，不是加严）
// ═══════════════════════════════════════════════════════════════════════════
//
//  **被钉住的缺陷**：公共头 `Inverse.h:65-68` 的**不变量**段写着「**超限解一律
//  报错而不裁剪**」，而增量入口改前**完全不校行程** ⇒ 实测目标刀尖 X = 900 mm
//  （该关节限 ±500）时返回 **`XN_OK`** 且 `joints[2] = 900.000000`
//  ⇒ **报成功却给出机床执行不了的关节值**（撞软限位 / 现场报警）。
//
//  **本段钉住**：① 超行程输入 ⇒ 增量入口**报错**，且与**主路径同款错误码**
//  （`XN_MACH_LIMIT`，既有错误码 ⇒ **不新增**）；② **不裁剪**（绝不返回夹到
//  边界后的"成功"解）；③ **合法输入不被误伤**（行程内的输入仍 `XN_OK`，且关节
//  值**不被夹**）。
void RunIncrementalTravelLimit(XnTestPartition& fx)
{
    XnMachineOpts m = TableTableOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnIkOpts opts = BaseIkOpts();

    // 零位刀尖与刀轴（公开 FK 生成，不手工编造）：T-T 链的零位刀尖在原点。
    const double q0[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    XnVec3 tipHome; XnAxis axHome;
    XN_CHECK_STATUS(XnIk_Forward(mach, q0, 5, &tipHome, &axHome));

    // ① 超行程：X = 900 mm（该关节限 ±500）⇒ 必须报错。
    {
        const XnVec3 tipFar = XnVec3{ tipHome.x + 900.0, tipHome.y, tipHome.z };
        XnIkSolveDetail inc;
        memset(&inc, 0, sizeof(inc));
        inc.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
        XN_CHECK_STATUS_EQ(XnIk_SolveIncremental(mach, &tipFar, &axHome, &opts, &inc),
                           XN_MACH_LIMIT);

        // 主路径**同输入同错误码**（回归契约的"同款"）。
        XnIkSolveDetail dir;
        memset(&dir, 0, sizeof(dir));
        dir.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
        XN_CHECK_STATUS_EQ(XnIk_SolveDetail(mach, &tipFar, &axHome, &opts, &dir),
                           XN_MACH_LIMIT);
    }

    // ②③ 合法输入（X = 499，限 ±500）⇒ 仍成功，且**不被裁剪**。
    {
        const XnVec3 tipNear = XnVec3{ tipHome.x + 499.0, tipHome.y, tipHome.z };
        XnIkSolveDetail inc;
        memset(&inc, 0, sizeof(inc));
        inc.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
        XN_CHECK_STATUS(XnIk_SolveIncremental(mach, &tipNear, &axHome, &opts, &inc));
        XN_CHECK_NEAR(inc.joints[2], 499.0, 1e-9,
                      "W205/D-w3：行程内的解不被裁剪到边界（仍报原值 499）");
    }
}

/// W215（D-4）：**零位刀轴预旋转到 +Z** 的断言体（由 `Unit.IkFkIkRoundTrip` 调用）。
///
/// **钉住的是什么**：闭式核的规范形式是 `V = R_{d0}(q0)·R_{d1}(q1)·(+Z)` ⇒ 它**假定**
/// 零位刀轴恰为 `+Z`；而 FK 用的是**真** `chain.toolFrame.z` ⇒ 零位刀轴 ≠ +Z 的
/// 机床（**卧式机**）解出的姿态**恒偏** `angle(toolFrame.z, +Z)` ⇒ ④ 的 FK 往返
/// 校核（**真链**）把错姿态候选**全部剔除** ⇒ 表现为「**全不可解**」（假阴性；
/// 安全面无恙——错解进不了刀路）。
///
/// **修法**：把**目标刀轴**与**每根旋转轴的零位轴向**一起按**最小旋转** `R`
/// （`R·toolFrame.z = +Z`）转到 `R` 系 ⇒ 核看到规范问题 ⇒ 解出的角度**仍是原链的
/// 角度**（FK 复核与限位校核**仍在真链上**）。
///
/// @note 本断言体同时钉住四条契约：① **可达姿态必解出**（能力面）；
///       ② **往返自洽**（FK∘IK = 恒等）；③ **确定性**（同输入两次跑**逐位相同**，
///       P6）；④ **真不可达仍报 `XN_MACH_LIMIT`**（**不静默降级**、**不裁剪**）；
///       ⑤ **分支等价性**（预旋转只是**换坐标**、不是换解 ⇒ 与「R 旋转等价机」的
///       解**逐位相同** ⇒ 顺带钉住「R 必须是**最小旋转**」）。
void RunPreRotationZeroToolAxis(XnTestPartition& fx)
{
    XnMachineOpts m = HorizontalTableTableOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnIkOpts opts = BaseIkOpts();

    /* ① **可达姿态 ⇒ 必须解得出**（D4 的**能力面**）。
     *   修前：卧式机的解**恒偏 90°** ⇒ ④ 的 FK 往返校核（真链）把候选**全部剔除**
     *   ⇒ 56 个目标**全部** `XN_MACH_LIMIT` ⇒ 本断言**变红**。 */
    const double q[5] = { 20.0, -15.0, 40.0, 30.0, -25.0 };
    XnVec3 tip;
    XnAxis axis;
    XN_CHECK_STATUS(XnIk_Forward(mach, q, 5, &tip, &axis));

    XnIkSolveDetail res;
    memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
    XN_CHECK_STATUS(XnIk_SolveDetail(mach, &tip, &axis, &opts, &res));
    XN_CHECK_EQ(res.nJoints, 5);
    /* ⚠️ 本机的**第二根旋转轴 = X** 与零位刀轴 **+X** 同轴 ⇒ 转它**不改**刀轴
     *   ⇒ 该轴角**不唯一** ⇒ 恒有 **1 根轴锁死** ⇒ 状态是 `XN_IK_AXIS_LOCKED`
     *   （公共头：「成功返回 `XN_OK`（**含 `AXIS_LOCKED`**：奇异是可解的）」）。
     *   这是**机床的几何事实**，不是缺陷 ⇒ 这里断言它，免得有人把锁死当失败。 */
    XN_CHECK_EQ(static_cast<long long>(res.status), static_cast<long long>(XN_IK_AXIS_LOCKED));
    XN_CHECK_TRUE(res.axisErr <= 1e-9);

    /* ② 往返：解出的角度代回 **FK** ⇒ 必须还原原刀位（位置与姿态都还原）。 */
    XnVec3 tip2;
    XnAxis axis2;
    XN_CHECK_STATUS(XnIk_Forward(mach, res.joints, 5, &tip2, &axis2));
    XN_CHECK_NEAR(Dist(tip, tip2), 0.0, kTipTolMm,
                  "D4：卧式机 FK(IK(FK(q))) 的刀尖偏差为 0");
    XN_CHECK_NEAR(AngleDeg(axis, axis2), 0.0, kAxisTolDeg,
                  "D4：卧式机 FK(IK(FK(q))) 的刀轴偏差为 0");

    /* ③ **确定性**（P6）：同一输入两次解 ⇒ **逐位相同**（比位模式，不比容差）。 */
    XnIkSolveDetail res2;
    memset(&res2, 0, sizeof(res2));
    res2.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
    XN_CHECK_STATUS(XnIk_SolveDetail(mach, &tip, &axis, &opts, &res2));
    XN_CHECK_TRUE(memcmp(res.joints, res2.joints, sizeof(res.joints)) == 0);
    XN_CHECK_EQ(res.nCandidates, res2.nCandidates);
    XN_CHECK_EQ(res.branchSel, res2.branchSel);

    /* ④ **真不可达仍报错**：本机的第二根旋转轴 = **X** 与零位刀轴 **+X** 同轴 ⇒
     *   转它**不改**刀轴 ⇒ 刀轴恒在 **XZ 平面**内 ⇒ 目标 (0,1,0) **真不可达**
     *   ⇒ 必须报 `XN_MACH_LIMIT`（**不得**静默降级、**不得**裁剪超限解）。 */
    const XnAxis unreachable = XnVec3{ 0.0, 1.0, 0.0 };
    XnIkSolveDetail resBad;
    memset(&resBad, 0, sizeof(resBad));
    resBad.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
    XN_CHECK_STATUS_EQ(XnIk_SolveDetail(mach, &tip, &unreachable, &opts, &resBad),
                       XN_MACH_LIMIT);

    /* ⑤ **分支等价性**：预旋转只是**换坐标**、不是换解 ⇒ 卧式机（工件系目标 a）与
     *   「R 旋转等价机」（**同一个**工件系目标 ⇒ 它的机床系目标 = R·a）的解**相同**
     *   （旋转角在 1e-9 度内、平移量在 1e-9 mm 内）。
     *   ⚠️ 这一条顺带钉住「R 必须把零位刀轴**转到 +Z**」：若 R 取错（哪怕只是
     *   方向错），解会整体偏掉 ⇒ 变红。
     *   ⚠️ **为什么用容差而不是 `memcmp`**：等价机的**工件系→机床系**复合变换走
     *   `MatFromFrame(partFrame)`，与库的预旋转 `MatRotAxis(R)` **不是同一个构造**
     *   ⇒ 机床系目标相差**末位** ⇒ 平移线性解的消元末位亦不同 ⇒ 位模式不可比。
     *   **位模式级的等价性**由离屏探针 `build/wave/w215/probe_w215.cpp` 的 W3 段
     *   实测（17/17 目标**逐位相同**，见 `w215_pre_rotation.md` ③）。 */
    double rm[9];
    PreRotationMatrix(XnVec3{ 1.0, 0.0, 0.0 }, rm);   // +X → +Z 的最小旋转（同式同序）
    XnMachineOpts meq = RotatedMachineOpts(HorizontalTableTableOpts(), rm);
    XnHandle eqMach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &meq, &eqMach));
    XnIkSolveDetail resEq;
    memset(&resEq, 0, sizeof(resEq));
    resEq.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
    XN_CHECK_STATUS(XnIk_SolveDetail(eqMach, &tip, &axis, &opts, &resEq));
    for (int32_t j = 0; j < 5; ++j) {
        XN_CHECK_NEAR(res.joints[j], resEq.joints[j], 1e-9,
                      "D4：预旋转只是换坐标 —— 与 R 旋转等价机的解相同（旋转角 1e-9 度 / 平移 1e-9 mm）");
    }

    /* ⑥ **立式机（零位刀轴 = +Z）不受影响**：预旋转此时 `R = I` ⇒ 库内**不碰任何
     *   数值** ⇒ 结果**逐位不变**。基线取**修前库**的实测值（位模式常量，见
     *   `build/wave/w215/w215_pre_rotation.md` ③）⇒ 任何对竖立机路径的数值扰动
     *   （哪怕只动末位）都会**变红**。
     *   ① 零位姿态（目标 = 链零位刀轴 +Z、刀尖 = 原点）：解**恒为全零**
     *      （`atan2(0,1) = 0` ⇒ **精确可表示** ⇒ 跨平台稳定）； */
    {
        XnMachineOpts mv = TableTableOpts();
        XnHandle machV = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &mv, &machV));
        const XnVec3 tipZero{ 0.0, 0.0, 0.0 };
        const XnAxis axisZero{ 0.0, 0.0, 1.0 };
        XnIkSolveDetail resV;
        memset(&resV, 0, sizeof(resV));
        resV.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
        XN_CHECK_STATUS(XnIk_SolveDetail(machV, &tipZero, &axisZero, &opts, &resV));
        XN_CHECK_EQ(static_cast<long long>(resV.status), static_cast<long long>(XN_IK_OK));
        XN_CHECK_EQ(resV.nCandidates, 2);          // 主支 + 补支（补支超行程 ⇒ 被剔）
        XN_CHECK_EQ(resV.branchSel, 0);            // 选中主支（全零位）
        for (int32_t j = 0; j < 5; ++j) {
            XN_CHECK_NEAR(resV.joints[j], 0.0, 1e-12,
                          "D4：立式机的零位姿态解逐位不变（修前基线 = 全零）");
        }
    }
}

/* ════════════════════════════════════════════════════════════════════════════
 *  W246：MIN_TURN 分块 DP 的「多候选选优」断言体
 * ════════════════════════════════════════════════════════════════════════════
 *
 *  **背景（D-245 派工）**：此前的实测构型里**每刀位只有 1 个候选** ⇒ 分块 DP 退化
 *  ⇒ **DP 的选优逻辑从未被验证过**。本断言体构造**每刀位 ≥2 支候选**的输入，
 *  把「选哪一支」逐位钉住。
 *
 *  **构型为什么是 T-T**：只有「两轴同时有闭式双支」的构型才枚举出 >1 候选
 *  （`src/IK/Inverse.cpp` 的 `XnIk_RotTableTable`：B 主支 + B 补支）。MIXED 族
 *  **恒 1 候选**（`include/XN/IK/Inverse.h:334`：`out->n` 恒为 1）⇒ DP 在 MIXED
 *  上必退化 ⇒ 选优无从验证。
 *
 *  **象限为什么是「翻转象限」**：T-T 的补支旋转角为 `B − 180°` / `180° − C`。
 *  普通象限（B 或 C 接近 0°）的补支会超出 ±120° 行程 ⇒ 补支被行程剔除 ⇒ 只剩
 *  1 支有效；B、C 同为约 60°..120° 时**两支都落在行程内** ⇒ 每刀位两支**都有效**
 *  （实测 40/40 点 `br.n == 2` 且两支均未超行程）。
 *
 *  **量具纪律**：全部期望值取自 **W246 探针 9 的实测输出**
 *  （`build/wave/w246/probe_mc9.out`），不是从规范推导的。
 */

/// W246：多候选刀路的**刀位数**（> 块长 32 ⇒ 跨块 ⇒ 分块 DP 真被触发）。
constexpr int32_t kMcPts = 40;

/// W246：T-T 旋轴的**行程**（度；与 `TableTableOpts()` 同值）。
constexpr double kMcRotTravel = 120.0;

/// W246：多候选刀路的**关节角序列**（第 i 个刀位）。
///
/// @note B、C 同为约 60°..120°（「翻转象限」）⇒ T-T 的补支也落在 ±120° 行程内
///       ⇒ 每刀位两支候选**都有效**（实测 40/40 点 `br.n == 2`）。
/// @note 平移关节取常数 ⇒ 旋转核的输入姿态只由 (B, C) 决定。
void McPathJoint(int32_t i, double q[5])
{
    const double t = static_cast<double>(i) / static_cast<double>(kMcPts - 1);
    q[0] = 110.0 - 40.0 * t;
    q[1] = 88.0 - 26.0 * t;
    q[2] = 10.0;
    q[3] = 5.0;
    q[4] = -3.0;
}

/// W246：造一条**多候选**刀路（FK 从已知关节角生成 ⇒ 每个刀位都可达）。
///
/// @return 刀路；失败时返回空指针（调用方以 REQUIRE 拦截）。
XnToolpath* BuildMcToolpath(XnArena* arena, XnHandle mach, int32_t nJoints)
{
    XnToolpath* tp = nullptr;
    if (XnToolpath_Create(arena, &tp) != XN_OK) {
        return nullptr;
    }
    if (XnToolpath_Reserve(tp, kMcPts) != XN_OK) {
        return nullptr;
    }
    for (int32_t i = 0; i < kMcPts; ++i) {
        double q[5];
        McPathJoint(i, q);
        XnVec3 tip;
        XnAxis axis;
        if (XnIk_Forward(mach, q, nJoints, &tip, &axis) != XN_OK) {
            return nullptr;
        }
        const XnMove mv = MakeFeedMove(tip, axis);
        if (XnToolpath_Push(tp, &mv) != XN_OK) {
            return nullptr;
        }
    }
    return tp;
}

/// W246：**MIN_TURN 分块 DP 的多候选选优**断言体（由
/// `Unit.IkBatchPathLongToolpathStackSafety` 调用）。
///
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
/// @note 钉的四件事：① 每刀位**确有 2 支候选**且两支都有效；② **DP 逐位选中
///       哪一支** ＋ 解的数值 ＋ **块边界（31→32）处**的连续性；③ **确定性**
///       （同输入连跑 3 次 ⇒ 逐位相同）；④ **失败语义**（`XN_OVERFLOW` 的需求数
///       ＋ 失败不改写调用方出参）。
/// @note ★ **W252：本组期望值已与 DP 缺陷修复同批更新**。改前钉的是**缺陷行为**
///       （多候选下 DP **恒选主支**、`turnTotal = 264.00000000000028`）⇒ 那是
///       「契约违背」的实测快照，不是承诺。改后钉的是**转角最优**（DP 真正最小化
///       累计转角）：逐位选**补支**、`turnTotal = 228.00000000000031`（与**独立
///       Viterbi 参考实现**逐位相同）。依据：《09 篇》§6.2（`XN_IK_MIN_TURN` ＝
///       `Σ_j |wrap180(Δq_j)|` **整段**最小；Pass 2 的 DP 递推 ＋ 回溯得全局最优
///       分支序列；且明文**否决**「逐点取 MIN_TURN」）＋ `include/XN/IK/IK.h:102`
///       ＋ `include/XN/IK/Inverse.h:205`（`turnTotal` ＝ MIN_TURN 的优化目标）。
/// @note ★ **W254：本组新增「前驱判据」的**可判别实例**（断言体第 ⑧ 节）。40 点实例
///       在 T-T 构型下**结构上不可判别**（跨族步长恒 ≥ 同族步长 ⇒ 混族路径永不更优）
///       ⇒ 另加 2 点实例（首点两支候选、次点仅主支）：**真最优 300**（**独立穷举**
///       2² 组合核对）／**旧判据 360** ⇒ 差 60 度 ⇒ 钉住「累计 ＋ 转移取最小」这一
///       **契约判据**本身（对应 `src/IK/Inverse.cpp` rev19）。
void RunMinTurnDpMultiCandidate(XnTestPartition& fx)
{
    /* ── 构型：T-T 五轴（双摆台）────────────────────────────────────────── */
    XnMachineOpts mo = TableTableOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &mo, &mach));

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    XnMachine machInfo;
    XN_CHECK_STATUS(XnMachine_Ask(mach, &machInfo));
    const int32_t nJoints = machInfo.chain.nJoints;
    XN_CHECK_EQ(nJoints, 5);

    /* ── ① 刀路：40 个刀位（跨过块长 32 ⇒ 分块 DP 真被触发）────────────── */
    XnToolpath* tp = BuildMcToolpath(arena, mach, nJoints);
    XN_REQUIRE_TRUE(tp != nullptr);
    XN_CHECK_EQ(XnToolpath_Count(tp), kMcPts);

    /* ── ② 批量解算（真实入口 `XnIkXf_SolvePath` ⇒ 内部走 MIN_TURN 分块 DP）─ */
    XnIkMoveSolve* det = nullptr;
    XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnIkMoveSolve, kMcPts, &det));
    XN_REQUIRE_TRUE(det != nullptr);
    for (int32_t i = 0; i < kMcPts; ++i) {
        det[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
    }
    XnIkPathStat stat;
    memset(&stat, 0, sizeof(stat));
    stat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
    XnIkPathReq req;
    memset(&req, 0, sizeof(req));
    req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
    req.cap = kMcPts;
    req.out = det;
    req.stat = &stat;

    XnIkOpts opts = BaseIkOpts();
    opts.mode = XN_IK_MIN_TURN;

    XN_CHECK_STATUS(XnIkXf_SolvePath(mach, tp, &opts, &req));
    XN_CHECK_EQ(stat.nOk, kMcPts);
    XN_CHECK_EQ(stat.nBad, 0);
    XN_CHECK_EQ(stat.nLocked, 0);
    XN_CHECK_EQ(stat.nSwapped, 0);
    XN_CHECK_EQ(static_cast<long long>(stat.lockedMask), 0LL);
    XN_CHECK_EQ(req.nOut, kMcPts);
    /* 总转角 = 首刀位**入口代价**（补支：|−70| + |92| = 162）＋ 39 步 × 1.692307692
     * = 228。实测 228.00000000000031（与 228 差 3.1e-13）⇒ 容差 1e-9 度。
     * ★ W252：改前钉的是 264（＝入口 198 ＋ 66，DP **恒选主支**）⇒ 那是**缺陷行为**
     *   的快照；改后钉**真最优** 228（与独立 Viterbi 参考实现**逐位相同**）。 */
    XN_CHECK_NEAR(stat.turnTotal, 228.0, 1e-9, "实测 228.00000000000031 ⇒ 与 228 差 3.1e-13");

    /* ── ③ 逐位：多候选 + DP 的选优结果 + 解的数值 ─────────────────────── */
    int32_t nTwoCand = 0;      // 枚举出 2 支候选的刀位数
    int32_t nPickedMain = 0;   // DP 选中**主支**（下标 0）的刀位数
    int32_t nPickedOther = 0;  // DP 选中**补支**（下标 1）的刀位数
    int32_t nNoMatch = 0;      // 两支都不匹配（异常）⇒ 应恒为 0
    int32_t firstNoMatch = -1;
    double maxStepSum = 0.0;
    double seamStepSum = 0.0;
    double maxPosErr = 0.0;
    double maxAxisErr = 0.0;

    for (int32_t i = 0; i < kMcPts; ++i) {
        const XnMove* view = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(tp, i, &view));
        XN_REQUIRE_TRUE(view != nullptr);

        /* ③a 旋转核的**分支表**（公开 API）：本刀位枚举出几支、共享诊断量。 */
        XnIkRotCtx rctx;
        memset(&rctx, 0, sizeof(rctx));
        rctx.structSize = static_cast<int32_t>(sizeof(XnIkRotCtx));
        rctx.nRot = 2;
        rctx.mode = XN_IK_MIN_TURN;
        rctx.lockAxis = -1;
        rctx.idx[0] = 0;
        rctx.idx[1] = 1;
        rctx.idx[2] = -1;
        rctx.tolDeg = 0.0;
        rctx.target = view->axis;
        rctx.rot[0] = machInfo.chain.joints[0];
        rctx.rot[1] = machInfo.chain.joints[1];
        XnIkRotBranches br;
        memset(&br, 0, sizeof(br));
        br.structSize = static_cast<int32_t>(sizeof(XnIkRotBranches));
        XN_CHECK_STATUS(XnIk_RotTableTable(&rctx, &br));
        XN_CHECK_EQ(br.n, 2);                               // **每刀位两个候选**
        XN_CHECK_EQ(static_cast<long long>(br.status), static_cast<long long>(XN_IK_OK));
        XN_CHECK_EQ(static_cast<long long>(br.lockedMask), 0LL);
        if (br.n == 2) {
            ++nTwoCand;
        }
        /* 两支**都**在旋轴行程内 ⇒ 被淘汰的那支是「合法备选」而非「超限作废」。 */
        bool bothWithin = true;
        for (int32_t b = 0; b < br.n; ++b) {
            for (int32_t r = 0; r < 2; ++r) {
                if (fabs(br.angle[b][r]) > kMcRotTravel) {
                    bothWithin = false;
                }
            }
        }
        XN_CHECK_TRUE(bothWithin);
        /* 两支**相距足够远** ⇒ 「选中哪一支」这件事**不歧义**。 */
        XN_CHECK_TRUE(fabs(br.angle[1][0] - br.angle[0][0]) > 90.0);

        /* ③b 批量明细的诊断量与解的数值。 */
        XN_CHECK_EQ(static_cast<long long>(det[i].status), static_cast<long long>(XN_IK_OK));
        XN_CHECK_EQ(static_cast<long long>(det[i].lockedMask), 0LL);
        XN_CHECK_EQ(det[i].nJoints, nJoints);
        double q[5];
        McPathJoint(i, q);
        /* ★ W252：DP 修好后选中的是**补支**（转角最优）⇒ 解**不再**等于 FK 输入的
         *   那一支（T‑T 的补支角 ＝ `B − 180°` / `180° − C`，见《09 篇》§4 的成对
         *   分支）⇒ 旋转关节的期望值**由 `q` 导出**（不是抄来的实测数）：
         *       joints[0] ＝ q[0] − 180；joints[1] ＝ 180 − q[1]
         *   平移关节随「手腕姿态」变（补支的姿态与主支不同 ⇒ 台面须反向补偿）⇒
         *   钉**实测值**（FK 输入为 (10, 5, −3) ⇒ 补支下为 (−10, −5, −3)）。
         *   ★ 刀尖/刀轴的**精确性**由 ③e 的 FK 往返校核保证（与选中哪一支无关）。 */
        XN_CHECK_NEAR(det[i].joints[0], q[0] - 180.0, 1e-9,
                      "实测：旋转轴 1 ＝ 补支 B − 180（偏差 ≤ 1.6e-14 度）");
        XN_CHECK_NEAR(det[i].joints[1], 180.0 - q[1], 1e-9,
                      "实测：旋转轴 2 ＝ 补支 180 − C（偏差 ≤ 1.4e-14 度）");
        XN_CHECK_NEAR(det[i].joints[2], -10.0, 1e-9,
                      "实测：平移轴 1 ＝ −10.0（补支姿态的台面补偿；偏差 ≤ 4e-15 mm）");
        XN_CHECK_NEAR(det[i].joints[3], -5.0, 1e-9,
                      "实测：平移轴 2 ＝ −5.0（同上；偏差 ≤ 3e-15 mm）");
        XN_CHECK_NEAR(det[i].joints[4], -3.0, 1e-9,
                      "实测：平移轴 3 ＝ −3.0（同上；逐位同值）");

        /* ③c **选中哪一支**：把解的旋转角与分支表逐支比对。 */
        int32_t picked = -1;
        for (int32_t b = 0; b < br.n; ++b) {
            const double db = fabs(det[i].joints[0] - br.angle[b][0]);
            const double dc = fabs(det[i].joints[1] - br.angle[b][1]);
            if (db <= 1e-9 && dc <= 1e-9) {
                picked = b;
                break;
            }
        }
        if (picked == 0) {
            ++nPickedMain;
        } else if (picked == 1) {
            ++nPickedOther;
        } else {
            ++nNoMatch;
            if (firstNoMatch < 0) {
                firstNoMatch = i;
            }
        }

        /* ③d 单点入口：候选数与被选中候选的诊断量（公开 API）。 */
        XnIkSolveDetail one;
        memset(&one, 0, sizeof(one));
        one.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
        XN_CHECK_STATUS(XnIk_SolveDetail(mach, &view->pt, &view->axis, &opts, &one));
        XN_CHECK_EQ(one.nCandidates, 2);                   // 枚举出两支
        XN_CHECK_EQ(static_cast<long long>(one.status), static_cast<long long>(XN_IK_OK));
        XN_CHECK_EQ(static_cast<long long>(one.lockedMask), 0LL);

        /* ③e FK 往返：解出的关节角必须还原目标刀位。 */
        XnIkVerify vf;
        memset(&vf, 0, sizeof(vf));
        vf.structSize = static_cast<int32_t>(sizeof(XnIkVerify));
        vf.nJoints = nJoints;
        vf.tip = view->pt;
        vf.axis = view->axis;
        for (int32_t j = 0; j < 6; ++j) {
            vf.joints[j] = det[i].joints[j];
        }
        XN_CHECK_STATUS(XnIk_VerifyFk(mach, &vf));
        XN_CHECK_TRUE(vf.posErr <= 1e-9);
        XN_CHECK_TRUE(vf.axisErr <= 1e-9);
        if (vf.posErr > maxPosErr) {
            maxPosErr = vf.posErr;
        }
        if (vf.axisErr > maxAxisErr) {
            maxAxisErr = vf.axisErr;
        }
    }

    /* ── ④ 汇总：**多候选确实存在** ＋ **DP 逐位选中补支**（转角最优）────── */
    XN_CHECK_EQ(nTwoCand, kMcPts);         // 40/40 刀位都有两个候选
    XN_CHECK_EQ(nPickedMain, 0);            // ★ W252：不再恒选主支（改前 40/40）
    XN_CHECK_EQ(nPickedOther, kMcPts);      // ★ W252：逐位选中**补支**（下标 1）
    XN_CHECK_EQ(nNoMatch, 0);               // 每点都能对上某一支
    XN_CHECK_EQ(firstNoMatch, -1);

    /* ── ⑤ 块边界连续性：步长恒定、块缝处无跳变 ───────────────────────── */
    for (int32_t i = 1; i < kMcPts; ++i) {
        const double dB = fabs(Wrap180(det[i].joints[0] - det[i - 1].joints[0]));
        const double dC = fabs(Wrap180(det[i].joints[1] - det[i - 1].joints[1]));
        XN_CHECK_NEAR(dB, 40.0 / 39.0, 1e-9,
                      "实测 dB ∈ [1.0256410256409936, 1.0256410256410504]");
        XN_CHECK_NEAR(dC, 26.0 / 39.0, 1e-9,
                      "实测 dC ∈ [0.66666666666661456, 0.66666666666674246]");
        const double s = dB + dC;
        if (s > maxStepSum) {
            maxStepSum = s;
        }
        if (i == kIkBlockSize) {
            seamStepSum = s;
        }
    }
    /* 块缝（31→32）处的步长 == 全程最大步长 ⇒ 分块处**无跳变**。 */
    XN_CHECK_NEAR(seamStepSum, maxStepSum, 1e-9,
                  "实测块缝步长 1.6923076923076792 == 全程最大 1.692307692307736");

    /* ── ⑥ 确定性（P6）：同输入连跑 3 次 ⇒ 明细与统计逐位相同 ─────────── */
    static XnIkMoveSolve firstDet[kMcPts];
    static XnIkPathStat firstStat;
    memcpy(firstDet, det, sizeof(XnIkMoveSolve) * kMcPts);
    firstStat = stat;
    for (int32_t run = 1; run < 3; ++run) {
        XnToolpath* tp2 = BuildMcToolpath(arena, mach, nJoints);
        XN_REQUIRE_TRUE(tp2 != nullptr);
        XnIkMoveSolve* det2 = nullptr;
        XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnIkMoveSolve, kMcPts, &det2));
        XN_REQUIRE_TRUE(det2 != nullptr);
        for (int32_t i = 0; i < kMcPts; ++i) {
            det2[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
        }
        XnIkPathStat stat2;
        memset(&stat2, 0, sizeof(stat2));
        stat2.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
        XnIkPathReq req2;
        memset(&req2, 0, sizeof(req2));
        req2.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
        req2.cap = kMcPts;
        req2.out = det2;
        req2.stat = &stat2;
        XN_CHECK_STATUS(XnIkXf_SolvePath(mach, tp2, &opts, &req2));
        int32_t diff = 0;
        for (int32_t i = 0; i < kMcPts; ++i) {
            if (memcmp(&firstDet[i], &det2[i], sizeof(det2[i])) != 0) {
                ++diff;
            }
        }
        XN_CHECK_EQ(diff, 0);
        XN_CHECK_TRUE(memcmp(&firstStat, &stat2, sizeof(stat2)) == 0);
    }

    /* ── ⑦ 失败语义：`XN_OVERFLOW` 的「需求数」与「失败不改写出参」───────── */
    {
        XnToolpath* tp3 = BuildMcToolpath(arena, mach, nJoints);
        XN_REQUIRE_TRUE(tp3 != nullptr);
        XnIkMoveSolve* det3 = nullptr;
        XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnIkMoveSolve, kMcPts, &det3));
        XN_REQUIRE_TRUE(det3 != nullptr);
        for (int32_t i = 0; i < kMcPts; ++i) {
            det3[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
        }
        det3[0].joints[0] = 12345.0;                  // 明细哨兵
        det3[0].joints[1] = 12345.0;
        XnIkPathStat stat3;
        memset(&stat3, 0, sizeof(stat3));
        stat3.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
        stat3.nOk = 777;                              // 统计哨兵
        XnIkPathReq req3;
        memset(&req3, 0, sizeof(req3));
        req3.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
        req3.cap = kMcPts - 1;                        // 容量不足 1 个刀位
        req3.out = det3;
        req3.stat = &stat3;
        const XnStatus ovf = XnIkXf_SolvePath(mach, tp3, &opts, &req3);
        XN_CHECK_STATUS_EQ(ovf, XN_OVERFLOW);
        /* 「需求数」= **刀位数**（40），与候选数（每点 2 支）无关。 */
        XN_CHECK_EQ(req3.nOut, kMcPts);
        /* 失败**不改写**调用方出参：统计哨兵、明细哨兵、刀路均保持原样。 */
        XN_CHECK_EQ(stat3.nOk, 777);
        XN_CHECK_EQ(stat3.nBad, 0);
        XN_CHECK_NEAR(stat3.turnTotal, 0.0, 1e-12, "失败不改写统计（turnTotal 仍为 0）");
        XN_CHECK_NEAR(det3[0].joints[0], 12345.0, 1e-12, "失败不改写明细");
        XN_CHECK_NEAR(det3[0].joints[1], 12345.0, 1e-12, "失败不改写明细");
        const XnMove* v3 = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(tp3, 0, &v3));
        XN_REQUIRE_TRUE(v3 != nullptr);
        XN_CHECK_EQ(v3->jointValid, 0);                // 不就地回填
    }

    /* ── ⑧ W254：**前驱判据**（累计 ＋ 转移 vs 局部步长）的**可判别实例**─────
     *  构型：T-T；两点的 FK 输入关节角：
     *     第 1 点 (B,C) = (120,120) ⇒ **两支候选都在旋轴行程内**：
     *        主支 (120,120)、补支 (B−180, 180−C) = (−60,60)；
     *     第 2 点 (B,C) = (90,30) ⇒ 补支 (B−180, 180−C) = (−90,150) 的 C **超行程**
     *        ⇒ 该行**只有主支** (90,30)（补支被限位剔除 ⇒ 该行**被迫换族**）。
     *  代价（《09 篇》§6.2：`Σ_r |wrap180(Δ)|` 逐轴求和）：
     *     入口代价（滚动 prev ＝ 0）：补支 |−60| + |60| = **120**；主支 |120| + |120| = **240**；
     *     转移代价（第 1 点 → 第 2 点）：
     *        补支→主支 = |wrap180(90−(−60))| + |wrap180(30−60)| = 150 + 30 = **180**；
     *        主支→主支 = |wrap180(90−120)| + |wrap180(30−120)| = 30 + 90 = **120**；
     *  ⇒ **真最优**（契约「**累计 ＋ 转移**取最小」）：取**补支** ⇒ 120 + 180 = **300**；
     *  ⇒ **旧判据**（按**局部步长**取最小 ⇒ 并列取最小下标）：取**主支** ⇒ 240 + 120 = **360**；
     *  ⇒ 二者差 **60 度** ⇒ 该实例**可判别**（W254 实测：修前 360、修后 300.00000000000011）。
     *  ★ 真最优值 **300** 由**独立穷举**（2² = 4 种分支组合全枚举）核对，**不是**取自实现。
     *  ★ 本组**不新增用例名**：并入已登记的 `Unit.IkBatchPathLongToolpathStackSafety`。
     */
    {
        const double qDisc[2][5] = {
            { 120.0, 120.0, 10.0, 5.0, -3.0 },
            { 90.0, 30.0, 10.0, 5.0, -3.0 }
        };
        XnToolpath* tpD = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpD));
        XN_REQUIRE_TRUE(tpD != nullptr);
        XN_CHECK_STATUS(XnToolpath_Reserve(tpD, 2));
        for (int32_t i = 0; i < 2; ++i) {
            XnVec3 tipD;
            XnAxis axisD;
            XN_CHECK_STATUS(XnIk_Forward(mach, qDisc[i], nJoints, &tipD, &axisD));
            const XnMove mvD = MakeFeedMove(tipD, axisD);
            XN_CHECK_STATUS(XnToolpath_Push(tpD, &mvD));
        }
        XnIkMoveSolve* detD = nullptr;
        XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnIkMoveSolve, 2, &detD));
        XN_REQUIRE_TRUE(detD != nullptr);
        for (int32_t i = 0; i < 2; ++i) {
            detD[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
        }
        XnIkPathStat statD;
        memset(&statD, 0, sizeof(statD));
        statD.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
        XnIkPathReq reqD;
        memset(&reqD, 0, sizeof(reqD));
        reqD.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
        reqD.cap = 2;
        reqD.out = detD;
        reqD.stat = &statD;
        XN_CHECK_STATUS(XnIkXf_SolvePath(mach, tpD, &opts, &reqD));
        XN_CHECK_EQ(statD.nOk, 2);
        XN_CHECK_EQ(statD.nBad, 0);
        /* 总转角 ＝ **真最优** 300（实测 300.00000000000011 ⇒ 与 300 差 1.1e-13 度）。
         * ★ 旧口径（局部步长取前驱）给出 360 ⇒ 本断言同时钉住「前驱判据」与「真最优」。 */
        XN_CHECK_NEAR(statD.turnTotal, 300.0, 1e-9,
                      "实测 300.00000000000011 ⇒ 与真最优 300 差 1.1e-13 度（旧口径为 360）");
        /* 选中的分支：第 1 点取**补支** (−60,60)（期望值由 FK 输入导出）、第 2 点取**主支**。 */
        XN_CHECK_NEAR(detD[0].joints[0], -60.0, 1e-9, "实测 −60.000000000000021（补支）");
        XN_CHECK_NEAR(detD[0].joints[1], 60.0, 1e-9, "实测 60.000000000000021（补支）");
        XN_CHECK_NEAR(detD[1].joints[0], 90.0, 1e-9, "实测 90（该点只有主支）");
        XN_CHECK_NEAR(detD[1].joints[1], 30.0, 1e-9, "实测 29.999999999999996（该点只有主支）");
    }

    /* ── ⑨ W255：**跨块边界的贪心 ≠ 全段最优**（分块 vs 整段）的可判别实例 ──
     *  构型：T‑T（旋轴行程 ±120°）；35 个刀位 ⇒ **跨块**（块长 32 ⇒ 块 0 = 刀位
     *  0..31、块 1 = 刀位 32..34）。
     *    刀位 0..31：FK 输入 (B,C) = (80,80) ⇒ 候选 0 = (80,80)、候选 1 = (−100,100)
     *                （两支**都在行程内** ⇒ 都有效）；
     *    刀位 32..34：FK 输入 (B,C) = (130,80) ⇒ 候选 0 = (130,80) 的 **B 超行程**
     *                ⇒ 无效；候选 1 = (−50,100) 有效 ⇒ **该点只剩补支** ⇒
     *                **块边界处被迫换族**。
     *  代价（《09 篇》§6.2 的 `Σ_r |wrap180(Δ)|` 逐轴求和）：
     *    入口（滚动 prev ＝ 0）：主支 160、补支 200；
     *    块 0 内逐点步长 ＝ 0；
     *    跨块步长（刀位 31 → 32）：主支→补支 = |wrap180(−50−80)| + |wrap180(100−80)|
     *      = 130 + 20 = **150**；补支→补支 = |wrap180(−50+100)| + 0 = **50**；
     *  ⇒ **分块 DP（现行实现）**：块 0 只看块内 ⇒ 选**主支**（160 < 200）⇒ 跨块按
     *    「相对上一块末位解」计 150 ⇒ **合计 310**；
     *  ⇒ **全段全局最优**（契约：「整段最小，非逐点」）：块 0 取**补支**（200）＋ 跨块
     *    50 ⇒ **合计 250** ⇒ **gap ＝ 60 度**。
     *  ★ 真最优值 **250** 由**独立参考实现**核对（`build/wave/w255/iso/build/wave/
     *    w255/ref_dp.cpp`：读取引擎转储的**真实候选图** ⇒ 对全刀路做**单次全局 DP**
     *    ＋ 回溯 ⇒ 250.00000000000003；同一参考实现复刻的**分块**值 310 与本引擎
     *    修前实测 309.99999999999994 一致 ⇒ 量具自洽）。
     *  ★ 本组**不新增用例名**：并入已登记的 `Unit.IkBatchPathLongToolpathStackSafety`。
     */
    {
        const int32_t kW255Pts = 35;
        XnToolpath* tpW = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpW));
        XN_REQUIRE_TRUE(tpW != nullptr);
        XN_CHECK_STATUS(XnToolpath_Reserve(tpW, kW255Pts));
        for (int32_t i = 0; i < kW255Pts; ++i) {
            double qW[5];
            qW[0] = (i < 32) ? 80.0 : 130.0;
            qW[1] = 80.0;
            qW[2] = 10.0;
            qW[3] = 5.0;
            qW[4] = -3.0;
            XnVec3 tipW;
            XnAxis axisW;
            XN_CHECK_STATUS(XnIk_Forward(mach, qW, nJoints, &tipW, &axisW));
            const XnMove mvW = MakeFeedMove(tipW, axisW);
            XN_CHECK_STATUS(XnToolpath_Push(tpW, &mvW));
        }
        XnIkMoveSolve* detW = nullptr;
        XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnIkMoveSolve, kW255Pts, &detW));
        XN_REQUIRE_TRUE(detW != nullptr);
        for (int32_t i = 0; i < kW255Pts; ++i) {
            detW[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
        }
        XnIkPathStat statW;
        memset(&statW, 0, sizeof(statW));
        statW.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
        XnIkPathReq reqW;
        memset(&reqW, 0, sizeof(reqW));
        reqW.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
        reqW.cap = kW255Pts;
        reqW.out = detW;
        reqW.stat = &statW;
        XN_CHECK_STATUS(XnIkXf_SolvePath(mach, tpW, &opts, &reqW));
        XN_CHECK_EQ(statW.nOk, kW255Pts);
        XN_CHECK_EQ(statW.nBad, 0);
        /* ★ 总转角 ＝ **全段最优** 250（修前分块实现为 309.99999999999994 ⇒ gap 60 度）。
         *   独立全局 DP 参考值 250.00000000000003 ⇒ 与 250 差 3e-14 度。 */
        XN_CHECK_NEAR(statW.turnTotal, 250.0, 1e-9,
                      "实测 250.00000000000003（修前 309.99999999999994 ⇒ 跨块贪心多 60 度）");
        /* 逐点选支：块 0（刀位 0..31）取**补支** (−100,100)；块 1（刀位 32..34）取
         * **补支** (−50,100)（该点的主支超行程 ⇒ 只剩补支）。 */
        for (int32_t i = 0; i < kW255Pts; ++i) {
            const double wantB = (i < 32) ? -100.0 : -50.0;
            XN_CHECK_NEAR(detW[i].joints[0], wantB, 1e-9,
                          "实测 −100.00000000000001（补支 B−180）/ −49.999999999999993");
            XN_CHECK_NEAR(detW[i].joints[1], 100.0, 1e-9, "实测 99.999999999999972（补支 180−C）");
        }
        XN_NOTE("W255/W257b 跨一块接缝实例（35 点）：全段最优 turnTotal=%.17g（改前分块 309.99999999999994）",
                statW.turnTotal);
    }

    /* ── ⑩ W257b：**跨两块接缝**的可判别实例（67 点）───────────────────────────
     *  构型（T-T 五轴，旋轴行程 ±120°）：块 0（刀位 0..31）＝ (B,C)=(80,80)
     *    （两支都在行程内）；块 1（刀位 32..63）＝ (130,80) ⇒ **主支超行程** ⇒
     *    该点**只剩补支** (−50,100)；块 2（刀位 64..66）＝ (80,80)。
     *  代价（《09 篇》§6.2 的 `Σ_r |wrap180(Δ)|` 逐轴求和）：
     *    入口（滚动 prev ＝ 0）：主支 160、补支 200；
     *    缝 0→1：主支→补支 ＝ |−50−80| + |100−80| ＝ 130+20 ＝ **150**；
     *            补支→补支 ＝ |−50+100| + 0 ＝ **50**；
     *    缝 1→2：补支→主支 ＝ |80+50| + |80−100| ＝ 130+20 ＝ **150**；
     *            补支→补支 ＝ |−100+50| + 0 ＝ **50**；
     *  ⇒ **全段全局最优**：入口取补支 200 ＋ 缝 50 ＋ 缝 50 ＝ **300**；
     *  ⇒ **分块最优**（改前）：块 0 取主支（160 < 200）⇒ 缝 150 ⇒ 块 1 累计 310
     *     ⇒ 块 2 的入口相对**滚动 prev**（块 1 末位解 ＝ 补支 −50,100）⇒ 补支 50
     *     ⇒ **360** ⇒ **gap 60 度**。
     *  ★ 本实例比 ⑨（35 点，单接缝）**多一处接缝** ⇒ 回溯遍的**跨块前驱传递**
     *    （`kPrev`）必须**跨两处接缝**正确 ⇒ 若回溯遍与前向遍不逐位相同
     *    （或跨块前驱传错），本用例**必然转红** ⇒ 它就是「两遍法逐位一致」的
     *    **测试级断言**（实测：回溯遍重算的末位 dp 向量与前向遍存下的向量逐位
     *    相同，否则实现会回落分块 DP ⇒ 本用例会拿到 360 而非 300）。
     */
    {
        const int32_t kW257bPts = 67;
        XnToolpath* tpX = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpX));
        XN_REQUIRE_TRUE(tpX != nullptr);
        XN_CHECK_STATUS(XnToolpath_Reserve(tpX, kW257bPts));
        for (int32_t i = 0; i < kW257bPts; ++i) {
            double qX[5];
            qX[0] = (i < 32) ? 80.0 : ((i < 64) ? 130.0 : 80.0);
            qX[1] = 80.0;
            qX[2] = 10.0;
            qX[3] = 5.0;
            qX[4] = -3.0;
            XnVec3 tipX;
            XnAxis axisX;
            XN_CHECK_STATUS(XnIk_Forward(mach, qX, nJoints, &tipX, &axisX));
            const XnMove mvX = MakeFeedMove(tipX, axisX);
            XN_CHECK_STATUS(XnToolpath_Push(tpX, &mvX));
        }
        XnIkMoveSolve* detX = nullptr;
        XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnIkMoveSolve, kW257bPts, &detX));
        XN_REQUIRE_TRUE(detX != nullptr);
        for (int32_t i = 0; i < kW257bPts; ++i) {
            detX[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
        }
        XnIkPathStat statX;
        memset(&statX, 0, sizeof(statX));
        statX.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
        XnIkPathReq reqX;
        memset(&reqX, 0, sizeof(reqX));
        reqX.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
        reqX.cap = kW257bPts;
        reqX.out = detX;
        reqX.stat = &statX;
        XN_CHECK_STATUS(XnIkXf_SolvePath(mach, tpX, &opts, &reqX));
        XN_CHECK_EQ(statX.nOk, kW257bPts);
        XN_CHECK_EQ(statX.nBad, 0);
        XN_CHECK_NEAR(statX.turnTotal, 300.0, 1e-9,
                      "实测 300.00000000000006（改前分块 360 ⇒ gap 60 度）");
        /* 逐点选支：块 0 → 补支 (−100,100)；块 1 → 补支 (−50,100)；块 2 → 补支 (−100,100)。 */
        for (int32_t i = 0; i < kW257bPts; ++i) {
            const double wantB = (i < 32) ? -100.0 : ((i < 64) ? -50.0 : -100.0);
            XN_CHECK_NEAR(detX[i].joints[0], wantB, 1e-9, "补支 B（−100 / −50）");
            XN_CHECK_NEAR(detX[i].joints[1], 100.0, 1e-9, "补支 C ＝ 100");
        }
        XN_NOTE("W257b 跨两块接缝实例（67 点）：全段最优 turnTotal=%.17g（改前分块 360 ⇒ gap 60 度）",
                statX.turnTotal);
    }

    /* ── ⑪ W257b：**失败路径逐位不变**（有点不可解 ⇒ 回落现行分块 DP）────────────
     *  构型：40 点 McPath 刀路，但**刀位 2** 换成不可达位姿（刀尖 X = 100000 mm
     *  ⇒ 远超行程 ⇒ 该点**无候选**）⇒ MIN_TURN 的全段 DP 在该点**断链** ⇒
     *  **放弃全局 DP ⇒ 主循环走现行分块 DP** ⇒ 行为与**改前**（提交态）**逐位一致**。
     *  ★ 块内传播的后果（与改前同）：块 0 的刀位 2 不可达 ⇒ 该块的累计代价自刀位 2
     *    起**全不可达** ⇒ 块 0 的**整块 32 个刀位**都取不到解 ⇒ `nBad` ＝ **32**
     *    （不是 1）⇒ 块 1（刀位 32..39）照常解出 ⇒ `nOk` ＝ **8**。
     *  ★ 期望值取自**改前实测**（提交态 HEAD 的同一实例，在隔离副本里逐点比对
     *    **逐位相同**）⇒ 这条断言就是「失败路径逐位不变」的**回归钉**。
     */
    {
        const int32_t kBadPts = kMcPts;
        XnToolpath* tpB = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpB));
        XN_REQUIRE_TRUE(tpB != nullptr);
        XN_CHECK_STATUS(XnToolpath_Reserve(tpB, kBadPts));
        for (int32_t i = 0; i < kBadPts; ++i) {
            double qB[5];
            McPathJoint(i, qB);
            XnVec3 tipB;
            XnAxis axisB;
            XN_CHECK_STATUS(XnIk_Forward(mach, qB, nJoints, &tipB, &axisB));
            XnMove mvB = MakeFeedMove(tipB, axisB);
            if (i == 2) {
                mvB = MakeFeedMove(XnVec3{ 100000.0, 0.0, 0.0 }, XnVec3{ 0.0, 0.0, 1.0 });
            }
            XN_CHECK_STATUS(XnToolpath_Push(tpB, &mvB));
        }
        XnIkMoveSolve* detB = nullptr;
        XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnIkMoveSolve, kBadPts, &detB));
        XN_REQUIRE_TRUE(detB != nullptr);
        for (int32_t i = 0; i < kBadPts; ++i) {
            detB[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
        }
        XnIkPathStat statB;
        memset(&statB, 0, sizeof(statB));
        statB.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
        XnIkPathReq reqB;
        memset(&reqB, 0, sizeof(reqB));
        reqB.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
        reqB.cap = kBadPts;
        reqB.out = detB;
        reqB.stat = &statB;
        XN_CHECK_STATUS_EQ(XnIkXf_SolvePath(mach, tpB, &opts, &reqB), XN_MACH_LIMIT);
        XN_CHECK_EQ(statB.nOk, 8);
        XN_CHECK_EQ(statB.nBad, 32);
        XN_CHECK_NEAR(statB.turnTotal, 155.69230769230776, 1e-9,
                      "实测 155.69230769230776（与改前逐位一致）");
        /* 块 0（刀位 0..31，含坏点 2）整块无解 ⇒ 明细标无解、`jointValid` ＝ 0。 */
        for (int32_t i = 0; i < 32; ++i) {
            XN_CHECK_EQ(static_cast<long long>(detB[i].status),
                        static_cast<long long>(XN_IK_NO_SOLUTION));
            const XnMove* mvB2 = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(tpB, i, &mvB2));
            XN_REQUIRE_TRUE(mvB2 != nullptr);
            XN_CHECK_EQ(mvB2->jointValid, 0);
        }
        /* 块 1（刀位 32..39）照常解出（逐点值取自改前实测）。 */
        XN_CHECK_NEAR(detB[32].joints[0], 77.179487179487182, 1e-9, "实测 77.179487179487182");
        XN_CHECK_NEAR(detB[32].joints[1], 66.666666666666671, 1e-9, "实测 66.666666666666671");
        XN_CHECK_NEAR(detB[39].joints[0], 70.0, 1e-9, "实测 70");
        XN_CHECK_NEAR(detB[39].joints[1], 62.0, 1e-9, "实测 62");
        XN_NOTE("W257b 失败路径（刀位 2 不可解）：nOk=%d nBad=%d turnTotal=%.17g（与改前逐位一致）",
                statB.nOk, statB.nBad, statB.turnTotal);
    }

    XN_NOTE("W246/W252 多候选 DP（转角最优）：每刀位 2 支候选 %d/%d｜DP 选支 主支 %d / 补支 %d"
            "｜turnTotal=%.17g｜块缝步长=%.17g（全程最大 %.17g）"
            "｜FK 往返 posErr=%.3e axisErr=%.3e",
            nTwoCand, kMcPts, nPickedMain, nPickedOther, stat.turnTotal, seamStepSum,
            maxStepSum, maxPosErr, maxAxisErr);

    XnArena_Destroy(arena);
}

/* ════════════════════════════════════════════════════════════════════════════
 *  W239（A18）：IK 求解次序重排 ＋「结构性 no-op」判据 —— 回归钉
 * ════════════════════════════════════════════════════════════════════════════
 *
 *  **被钉的两件事**（0.3.0 版本批 A18 的公共行为变更）：
 *
 *  ① **致命计数剔除「结构性 no-op 轴」** —— 立式 MIXED3 的「第 3 根旋转轴与刀轴
 *     零位向共线」⇒ 该轴对刀轴**恒等 no-op** ⇒ 它**不占用**一个「用来满足刀轴
 *     约束」的自由度 ⇒ **不计入**「≥2 轴锁死」的致命计数 ⇒ ⇒ 「刀轴恰为 ±Y」的
 *     两个目标**由真失败变为可解**（立式 MIXED3：54/56 ⇒ **56/56**）。
 *     ★ 但它**仍如实报进 `lockedMask`**（对刀轴确实不唯一）⇒ 上游仍沿用其值。
 *
 *  ② **锁死状态如实上报** —— 原先被 MIXED 回退**掩盖**的「本候选确实锁死」，现在
 *     如实反映在 `status`（`XN_IK_OK` ⇒ `XN_IK_AXIS_LOCKED`）与 `lockedMask`
 *     （0 ⇒ 2）**两个字段**上。
 *
 *  **量具纪律**：期望值全部来自**实测**（W239 的 A/B 逐例差分，
 *  `build/wave/w239/out/{base,new}.txt`），不是从规范推导的。
 */

namespace {

/// MIXED3 机床构造器。
///
/// @param horizontal 真 ⇒ **卧式**（零位刀轴 = +X）；假 ⇒ **立式**（零位刀轴 = +Z）。
/// @param nonZeroOrigin 真 ⇒ 每个关节给**非零**原点（测「结构性 no-op」判据在
///        非零关节原点下的行为；W236 自曝缺口 ①）。
///
/// @note 布局固定为 **FRONT**（3 根旋转轴**全在**平移块之前）⇒ 这正是「换值轴位于
///       平移块**上游** ⇒ 改前必失配」的布局。
/// @note 旋转轴向固定为 **Y / X / Z** ⇒ 第 3 根（Z）的零位轴向 ∥ 零位刀轴
///       （立式 +Z、卧式 +X？⇒ 卧式时第 3 轴是 Z 而刀轴是 X ⇒ **不**共线）。
///       ⇒ **卧式机没有结构性 no-op 轴** ⇒ 它的锁死是**位形性**的（真锁死）。
XnMachineOpts Mixed3MachineOpts(bool horizontal, bool nonZeroOrigin)
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = horizontal ? "W239_MIXED3_H" : "W239_MIXED3_V";
    o.chain.kin = XN_KIN_MIXED;
    o.chain.nJoints = 6;
    o.chain.toolFrame = BaseFrame();
    if (horizontal) {
        // 零位刀轴 = +X（x = +Y、y = +Z；右手系）
        o.chain.toolFrame.z = XnVec3{ 1.0, 0.0, 0.0 };
        o.chain.toolFrame.x = XnVec3{ 0.0, 1.0, 0.0 };
        o.chain.toolFrame.y = XnVec3{ 0.0, 0.0, 1.0 };
    }
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    o.wcs.frame = BaseFrame();

    // 物理串联序：[旋1][旋2][旋3][X][Y][Z]（旋转**全在**平移块之前 = FRONT）
    o.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_ROTARY, 0.0, 0.0, 1.0, -120.0, 120.0);
    o.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -500.0, 500.0);
    o.chain.joints[5] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -500.0, 500.0);

    if (nonZeroOrigin) {
        const XnVec3 org[6] = {
            XnVec3{  12.0,  0.0,   0.0}, XnVec3{   0.0, 25.0,   0.0},
            XnVec3{   0.0,  0.0,  -8.0}, XnVec3{   3.5,  1.25, -2.0},
            XnVec3{  -4.0,  0.5,   6.0}, XnVec3{   1.0, -2.0,   3.0}
        };
        for (int32_t j = 0; j < 6; ++j) { o.chain.joints[j].origin = org[j]; }
    }
    return o;
}

/// 由倾角/方位构造目标刀轴（度）。
XnAxis TiltAzAxis(double tiltDeg, double azDeg)
{
    const double kDeg2Rad = 0.01745329251994329577;
    const double t = tiltDeg * kDeg2Rad;
    const double p = azDeg * kDeg2Rad;
    return XnAxis{ std::sin(t) * std::cos(p), std::sin(t) * std::sin(p), std::cos(t) };
}

/// W239 的目标网格（与 W234/W236 **同常量** ⇒ 数字可互证）。
const double kW239Tilts[] = { 0.0, 1.0, 10.0, 30.0, 45.0, 60.0, 90.0 };
constexpr int32_t kW239NTilts = 7;
const double kW239Azs[] = { 0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0 };
constexpr int32_t kW239NAzs = 8;

}  // namespace

/* ── ① 致命计数剔除「结构性 no-op 轴」：立式 MIXED3 由 54/56 ⇒ 56/56 ────────── */
XN_TEST(Unit, IkAxisLockFatalCountConvention)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts o = Mixed3MachineOpts(false, false);      // 立式
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &o, &mach));

    XnIkOpts opts = BaseIkOpts();
    const XnVec3 tip{ 0.0, 0.0, 0.0 };

    int32_t nOk = 0;
    int32_t nAxisLock = 0;
    int32_t nLimit = 0;
    int32_t nMaskThird = 0;                                 // lockedMask 含第 3 轴（bit 2）
    int32_t nMaskBoth = 0;                                  // lockedMask 同时含 bit 0 与 bit 2
    for (int32_t ti = 0; ti < kW239NTilts; ++ti) {
        for (int32_t pi = 0; pi < kW239NAzs; ++pi) {
            const XnAxis ax = TiltAzAxis(kW239Tilts[ti], kW239Azs[pi]);
            XnIkSolveDetail res;
            memset(&res, 0, sizeof(res));
            res.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
            const XnStatus rc = XnIk_SolveDetail(mach, &tip, &ax, &opts, &res);
            if (rc == XN_OK) {
                ++nOk;
            } else if (rc == XN_MACH_AXIS_LOCK) {
                ++nAxisLock;
            } else if (rc == XN_MACH_LIMIT) {
                ++nLimit;
            }
            if (rc == XN_OK) {
                if ((res.lockedMask & 0x4) != 0) { ++nMaskThird; }
                if (res.lockedMask == 0x5) { ++nMaskBoth; }
            }
        }
    }

    /* ★ 能力面：立式 MIXED3 **56/56**（改前 54/56 ⇒ 2 例 `XN_MACH_AXIS_LOCK`）。 */
    XN_CHECK_EQ(nOk, 56);
    XN_CHECK_EQ(nAxisLock, 0);
    XN_CHECK_EQ(nLimit, 0);
    /* ★ 诚实面：第 3 根轴（结构性 no-op）**仍如实报进 `lockedMask`** ⇒ 54 个目标
     *   的掩码含 bit 2；其中 2 个「刀轴恰为 ±Y」的目标**同时**含 bit 0 与 bit 2
     *   （掩码 = 5）⇒ 正是这 2 例在改前被判「双锁死 ⇒ 真失败」。 */
    XN_CHECK_EQ(nMaskThird, 56);
    XN_CHECK_EQ(nMaskBoth, 2);

    /* ★ **非零关节原点**下判据行为不变（W236 自曝缺口 ①）：同一族、每个关节原点
     *   非零 ⇒ 仍是 56/56、0 例真失败、掩码分布逐例相同。 */
    {
        XnMachineOpts on = Mixed3MachineOpts(false, true);
        XnHandle machN = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &on, &machN));
        int32_t nOk2 = 0;
        int32_t nAL2 = 0;
        int32_t nM2 = 0;
        for (int32_t ti = 0; ti < kW239NTilts; ++ti) {
            for (int32_t pi = 0; pi < kW239NAzs; ++pi) {
                const XnAxis ax = TiltAzAxis(kW239Tilts[ti], kW239Azs[pi]);
                XnIkSolveDetail res;
                memset(&res, 0, sizeof(res));
                res.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
                const XnStatus rc = XnIk_SolveDetail(machN, &tip, &ax, &opts, &res);
                if (rc == XN_OK) { ++nOk2; } else if (rc == XN_MACH_AXIS_LOCK) { ++nAL2; }
                if (rc == XN_OK && (res.lockedMask & 0x4) != 0) { ++nM2; }
            }
        }
        XN_CHECK_EQ(nOk2, 56);
        XN_CHECK_EQ(nAL2, 0);
        XN_CHECK_EQ(nM2, 56);
    }

    TeardownPartition(&fx);
}

/* ── ② 20 例「仅解不同」：锁死状态**如实上报**（`status` ＋ `lockedMask` 双钉）── */
XN_TEST(Unit, IkLockedMaskHonestReport)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    /* 卧式 MIXED3（零位刀轴 = +X）：第 3 根轴（Z）**不**与刀轴共线 ⇒ 无结构性
     * no-op 轴 ⇒ 它的锁死是**位形性**的（真锁死）⇒ 这 20 例在改前被 MIXED 回退
     * **掩盖**（报 `XN_IK_OK`、掩码 0），改后**如实上报**。 */
    XnMachineOpts o = Mixed3MachineOpts(true, false);
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &o, &mach));

    XnMachine info;
    memset(&info, 0, sizeof(info));
    XN_CHECK_STATUS(XnMachine_Ask(mach, &info));
    const int32_t nJoints = info.chain.nJoints;
    int32_t ridx[3] = { -1, -1, -1 };
    int32_t nRot = 0;
    for (int32_t j = 0; j < nJoints && nRot < 3; ++j) {
        const XnJointType jt = info.chain.joints[j].type;
        if (jt == XN_JOINT_ROTARY || jt == XN_JOINT_MILLAR) {
            ridx[nRot] = j;
            ++nRot;
        }
    }
    XN_CHECK_EQ(nRot, 3);

    /* 20 个「数值真变」的目标（W239 实测的逐例清单：族 MH、刀尖 (10,0,−5)）：
     *   C2（链式 prev）3 个 + F2（定值 prev）17 个。 */
    struct Case { int32_t mode; double tilt; double az; };
    const Case cases[20] = {
        { 1,  1.0, 180.0}, { 1, 10.0, 180.0}, { 1, 30.0, 180.0},
        { 2,  0.0,   0.0}, { 2,  0.0,  45.0}, { 2,  0.0,  90.0}, { 2,  0.0, 135.0},
        { 2,  0.0, 180.0}, { 2,  0.0, 225.0}, { 2,  0.0, 270.0}, { 2,  0.0, 315.0},
        { 2,  1.0,   0.0}, { 2,  1.0, 180.0}, { 2, 10.0,   0.0}, { 2, 10.0, 180.0},
        { 2, 30.0,   0.0}, { 2, 30.0, 180.0}, { 2, 45.0,   0.0}, { 2, 60.0,   0.0},
        { 2, 90.0,   0.0}
    };
    const XnVec3 tip{ 10.0, 0.0, -5.0 };          // 刀尖**不在原点** ⇒ 平移解 ≠ 0

    /* C2 的滚动 prev：逐点把上一刀的解接成 `prev`（镜像真实入口的逐点推进）。 */
    double chained[6] = { 0, 0, 0, 0, 0, 0 };
    /* F2 的定值 prev：旋转关节 {45, −30, 20}°、线性 0。 */
    double fixed[6] = { 0, 0, 0, 0, 0, 0 };
    const double kFix[3] = { 45.0, -30.0, 20.0 };
    for (int32_t r = 0; r < nRot && r < 3; ++r) { fixed[ridx[r]] = kFix[r]; }

    int32_t nChecked = 0;
    for (int32_t ci = 0; ci < 20; ++ci) {
        const Case& c = cases[ci];
        const XnAxis ax = TiltAzAxis(c.tilt, c.az);
        XnIkOpts opts = BaseIkOpts();
        opts.nPrev = nJoints;
        const double* src = (c.mode == 1) ? chained : fixed;
        for (int32_t j = 0; j < 6; ++j) { opts.prev[j] = src[j]; }

        XnIkSolveDetail res;
        memset(&res, 0, sizeof(res));
        res.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
        const XnStatus rc = XnIk_SolveDetail(mach, &tip, &ax, &opts, &res);

        /* ★ ① 返回码仍是**成功**（奇异是可解的）——改前也是成功 ⇒ **无回归**。 */
        XN_CHECK_STATUS(rc);
        /* ★ ② `status` 字段：改前 `XN_IK_OK`（被 MIXED 回退掩盖）⇒ 改后
         *   **`XN_IK_AXIS_LOCKED`**（如实上报「本候选确实锁死」）。 */
        XN_CHECK_EQ(static_cast<long long>(res.status),
                    static_cast<long long>(XN_IK_AXIS_LOCKED));
        /* ★ ③ `lockedMask` 字段：改前 **0** ⇒ 改后 **2**（bit 1 = 链内第 1 根
         *   旋转轴锁死）⇒ 上游据此沿用上一刀位的该轴值。 */
        XN_CHECK_EQ(res.lockedMask, 2);
        /* ★ ④ 解仍是**合法解**：FK 往返校核必须过（层内自检已过 ⇒ 再验一次）。 */
        XnIkVerify vf;
        memset(&vf, 0, sizeof(vf));
        vf.structSize = static_cast<int32_t>(sizeof(XnIkVerify));
        vf.nJoints = nJoints;
        vf.tip = tip;
        vf.axis = ax;
        for (int32_t j = 0; j < 6; ++j) { vf.joints[j] = res.joints[j]; }
        XN_CHECK_STATUS(XnIk_VerifyFk(mach, &vf));
        XN_CHECK_TRUE(vf.posErr <= 1e-6);
        XN_CHECK_TRUE(vf.axisErr <= 0.01);

        if (c.mode == 1) {
            for (int32_t j = 0; j < 6; ++j) { chained[j] = res.joints[j]; }
        }
        ++nChecked;
    }
    XN_CHECK_EQ(nChecked, 20);

    TeardownPartition(&fx);
}

/* ── ③ **真实入口** ＋ `MIN_TURN` 分块 DP（W236 自曝缺口 ②）────────────────── */
XN_TEST(Unit, IkPathRealEntryMinTurn)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts o = Mixed3MachineOpts(false, false);      // 立式 MIXED3
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &o, &mach));

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    /* 刀路：56 个目标（tilt-major）⇒ **跨过 `MIN_TURN` 的块长 32** ⇒ 分块 DP
     * 真被触发（不是只跑一块）。 */
    const int32_t n = kW239NTilts * kW239NAzs;
    XnToolpath* tp = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
    XN_REQUIRE_TRUE(tp != nullptr);
    XN_CHECK_STATUS(XnToolpath_Reserve(tp, n));
    for (int32_t ti = 0; ti < kW239NTilts; ++ti) {
        for (int32_t pi = 0; pi < kW239NAzs; ++pi) {
            const XnMove mv = MakeFeedMove(XnVec3{ 0.0, 0.0, 0.0 },
                                           TiltAzAxis(kW239Tilts[ti], kW239Azs[pi]));
            XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));
        }
    }
    XN_CHECK_EQ(XnToolpath_Count(tp), n);

    XnIkMoveSolve* det = nullptr;
    XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnIkMoveSolve, n, &det));
    XN_REQUIRE_TRUE(det != nullptr);
    for (int32_t i = 0; i < n; ++i) {
        det[i].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
    }
    XnIkPathStat stat;
    memset(&stat, 0, sizeof(stat));
    stat.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
    XnIkPathReq req;
    memset(&req, 0, sizeof(req));
    req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
    req.cap = n;
    req.out = det;
    req.stat = &stat;

    XnIkOpts opts = BaseIkOpts();
    opts.mode = XN_IK_MIN_TURN;

    /* ★ 真实入口（`XnIkXf_SolvePath`）：改前整条刀路报 `XN_MACH_AXIS_LOCK`
     *   （第 2 块里的 ±Y 目标触发致命计数 ⇒ **整轮枚举中止**）⇒ 改后 **56/56 全解**。 */
    XN_CHECK_STATUS(XnIkXf_SolvePath(mach, tp, &opts, &req));
    XN_CHECK_EQ(stat.nOk, 56);
    XN_CHECK_EQ(stat.nBad, 0);
    XN_CHECK_EQ(req.nOut, 56);
    /* 每个刀位都被解出并回填（`jointValid = 1`）。 */
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* view = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(tp, i, &view));
        XN_CHECK_EQ(view->jointValid, 1);
        XN_CHECK_EQ(static_cast<long long>(det[i].status),
                    static_cast<long long>(XN_IK_AXIS_LOCKED));
    }

    /* ★ 另一条真实入口（`XnIk_SolvePathDetail`）：同一口径的统计必须一致。 */
    XnIkPathStat stat2;
    memset(&stat2, 0, sizeof(stat2));
    stat2.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
    XN_CHECK_STATUS(XnIk_SolvePathDetail(mach, tp, &opts, &stat2));
    XN_CHECK_EQ(stat2.nOk, 56);
    XN_CHECK_EQ(stat2.nBad, 0);
    XN_CHECK_EQ(stat2.turnTotal, stat.turnTotal);      // 两条入口逐位一致

    XnArena_Destroy(arena);
    TeardownPartition(&fx);
}

// ═══════════════════════════════════════════════════════════════════════════
//  W3ik：批量 IK **公开门面** `XnIk_SolvePath` 的契约
// ═══════════════════════════════════════════════════════════════════════════
//
//  **为什么现在补这一组**：G6 的 `K-01` 套件本轮起改测**批量入口**
//  `XnIk_SolvePath`（`bench/BenchMain.cpp` 的 `SuiteK01`）⇒ 门禁**首次度量**
//  这条路径 ⇒ ⇒ 它必须「**先正确、后快**」⇒ ⇒ 本组把公共头
//  `include/XN/IK/IK.h` 的 `XnIk_SolvePath` 契约**逐条**钉住。
//
//  **契约锚点**（`include/XN/IK/IK.h`，行号为导航、**函数名为锚**）：
//  · `IK.h:200`     @brief「批量求解整条刀路（**就地回填** Move 的 A/B/C 与
//                    jointValid）」
//  · `IK.h:202`     `tp` 刀路（**可写**；本函数就地修改 `joint*` 字段）
//  · `IK.h:204-207` `nOk` / `nBad` / `nLocked` 三个计数出参**可空**
//  · `IK.h:208-210` `nBad > 0` ⇒ 返回 `XN_MACH_LIMIT`（⚠️ 该码**同时覆盖**
//                    「不可达」与「超限」⇒ 宿主侧**分不开** ⇒ **只可断言
//                    「返回码 + 计数」**，**不可断言「原本几何不可达」**）
//  · `IK.h:211-213` `jointValid = 0` 的 Move 表示该刀位未解出 ⇒ 下游必须回退
//                    到固定姿态而**不得沿用上一组角度**（那会造成跳变）
//  · `IK.h:214-218` 非有限浮点入参（`tolDeg` ＋ `work` 帧**十二个**分量）⇒
//                    `XN_BAD_PARAM`，且**失败路径不改写** `nOk` / `nBad` /
//                    `nLocked`、**刀路不被就地回填**
//  · `IK.h:219-221` **A/B/C 取「链中按物理串联序排列的旋转关节」**（≤3 个），
//                    **不是** `joints[3..5]`
//
//  **本组的三个纪律**：
//  ① **探针优先于读码**：所有期望值取自**实测**（离屏探针
//     `build/_lead/w3ik/probe*.cpp` 的读数登记在下面的 `XN_NOTE` 里），
//     不是从实现里"读"出来的推理。
//  ② **逐位而非近似**：解的比较一律 `memcmp` 比**位模式**（十进制打印会丢低位
//     ⇒ 只能证"接近"，不能证"相同"）。
//  ③ **不预设**：`nOk` / `nBad` / `nLocked` 的具体值由实测给出。

/// 回填**前**的哨兵角（度）：刻意的**非零**且**越界**值 ⇒
/// 「回填确实发生」可被**直接**观察（若用 0，则「解出的角恰为 0」与
/// 「根本没写」**不可区分**——T-H 机型第 0 刀位的两个旋转角**恰好都是 0**）。
constexpr double kW3ikAbcSentinel = -12345.0;

/// 块缝处的**步长上限**（度）：旋转关节行程是 ±120° ⇒ 取行程的 1/4。
/// **为什么需要它**：批量入口按**块长 32** 分块（`SolvePathCore` 的
/// `kMinTurnBlock`）⇒ 若块内的**增量播种**（`eff.prev` 跨块推进）坏了，
/// 块缝处会**换支** ⇒ 步长跳到**关节行程量级**（≥ 数十度）⇒ ⇒ 该上限
/// （30° ≪ 120°）足以判红，而正常实例的**实测**块缝步长是**个位数**度。
constexpr double kW3ikSeamStepMaxDeg = 30.0;

/// W3ik：在**一台**已建好的机床上，跑一遍批量门面的**成功路径**契约。
///
/// @param mach 机床句柄。
/// @param tag  机型标签（仅用于 `XN_NOTE` 的可读输出）。
/// @param judgeCounts 是否把**计数**（`XN_OK` / `nOk` / `nBad` / `nLocked` /
///        `nOk+nBad == 刀路长度`）也作为**判据**再钉一遍。
/// @note 独立成函数而非独立用例：见文件头「导出」段的登记。
/// @note ★ **去重纪律（对 HEAD 的既有 4 处调用点）**：`HEAD:tests/Unit/TestIk.cpp`
///       的 `:1046`（**T-T**、5 条 Move）**已钉**「正常批量解算 ⇒ `XN_OK` ＋
///       `nOk == 5` ＋ `nBad == 0` ＋ `nLocked == 0`」⇒ ⇒ **T-T 上本组不再重复**
///       这几条计数判据（只留**前置守卫**）；**计数判据只在 T-H 上跑**（T-H 在
///       HEAD 里**零覆盖**，且是 G6 的 K-01 本轮起度量的机型）。
///       其余判据（逐条回填 / 哨兵改写 / 行程区间 / 逐点逐位 / 块缝连续性）
///       HEAD **一处都没有**（`:1847-1852` 只比**末点**的 `jointValid`/`a`/`b`）。
void W3ikFacadeSuccessOn(XnHandle mach, const char* tag, bool judgeCounts)
{
    /* ── 链信息：从机床模型**取**，不写死（写死会在链定义变动时静默失配）── */
    XnMachine mi;
    memset(&mi, 0, sizeof(mi));
    XN_CHECK_STATUS(XnMachine_Ask(mach, &mi));
    const int32_t nJoints = mi.chain.nJoints;
    int32_t ridx[3] = { -1, -1, -1 };
    int32_t nRot = 0;
    for (int32_t j = 0; j < nJoints; ++j) {
        const XnJointType jt = mi.chain.joints[j].type;
        if (jt == XN_JOINT_ROTARY || jt == XN_JOINT_MILLAR) {
            if (nRot < 3) {
                ridx[nRot] = j;
            }
            ++nRot;
        }
    }
    XN_REQUIRE_TRUE(nRot >= 2);
    XN_REQUIRE_TRUE(nRot <= 3);          // `a/b/c` 最多承载 3 个旋转关节

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    /* ── 造刀路：40 条 Move（**跨过块长 32** ⇒ 第 32/33 刀位落在块缝两侧）── */
    const int32_t n = 40;
    XnToolpath* tp = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
    XN_REQUIRE_TRUE(tp != nullptr);
    XN_CHECK_STATUS(XnToolpath_Reserve(tp, n));
    for (int32_t i = 0; i < n; ++i) {
        XnVec3 tip;
        XnAxis axis;
        MakeReachablePose(mach, i, &tip, &axis);
        XnMove mv = MakeFeedMove(tip, axis);
        /* 回填**前**的哨兵（IR 写入门不校验 `a/b/c`：`jointValid == 0` 时
         * 只要求 `pt`/`center`/`feed`/`rpm`/`rpmMax`/`radius` 有限）。 */
        mv.a = kW3ikAbcSentinel;
        mv.b = kW3ikAbcSentinel;
        mv.c = kW3ikAbcSentinel;
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));
    }
    XN_CHECK_EQ(XnToolpath_Count(tp), n);

    /* ── 批量解算（**公开门面** `XnIk_SolvePath`）─────────────────────── */
    const XnIkOpts opts = BaseIkOpts();
    int32_t nOk = -1;
    int32_t nBad = -1;
    int32_t nLocked = -1;
    const XnStatus st = XnIk_SolvePath(mach, tp, &opts, &nOk, &nBad, &nLocked);
    /* 返回码与计数：**T-H 上才作判据**（HEAD 的 `:1046` 已在 **T-T** 上钉过
     * 同一组，见本函数头注）；T-T 上只作**前置守卫**（后续判据依赖它）。 */
    XN_REQUIRE_TRUE(st == XN_OK);
    if (judgeCounts) {
        XN_CHECK_STATUS(st);
        XN_CHECK_EQ(nOk, n);
        XN_CHECK_EQ(nBad, 0);
        XN_CHECK_EQ(nLocked, 0);
        XN_CHECK_EQ(nOk + nBad, n);      // 解出 + 坏点 == 刀路长度
    }

    /* ── 逐条读回**就地回填**（`IK.h:200` / `:211-213` / `:219-221`）──── */
    double prev[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    double lastAbc[3] = { 0.0, 0.0, 0.0 };
    XnIkOpts one = opts;
    one.nPrev = nJoints;                 // `prev` 有效（首刀位取 0）
    int32_t nValid = 0;                  // `jointValid == 1` 的刀位数
    int32_t nAbcWritten = 0;             // A/B/C 与哨兵**不同**的刀位数
    int32_t nOutOfRange = 0;             // A/B/C 越出关节行程限位的刀位数
    int32_t nMismatch = 0;               // 批量 vs 逐点**不一致**的刀位数
    int32_t firstMismatch = -1;
    double maxStep = 0.0;                // 相邻刀位 |ΔA|+|ΔB|+… 的最大值
    int32_t maxStepAt = -1;
    double seamStep = 0.0;               // 跨块缝（31→32→33）的最大步长
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(tp, i, &mv));
        const double abc[3] = { mv->a, mv->b, mv->c };

        /* ① `jointValid` 置位（该字段**只有**回填路径会写） */
        if (mv->jointValid == 1) {
            ++nValid;
        }

        /* ② **确实被改写**：A/B/C 不再是回填前的哨兵 */
        if (abc[0] != kW3ikAbcSentinel && abc[1] != kW3ikAbcSentinel &&
            abc[2] != kW3ikAbcSentinel) {
            ++nAbcWritten;
        }

        /* ③ **落在合法范围**：A/B/C 恒取对应**旋转关节**的行程区间；
         *    旋转关节不足 3 个时，多余槽位恒 0（`BackfillAbc`）。 */
        for (int32_t r = 0; r < 3; ++r) {
            if (r >= nRot) {
                if (abc[r] != 0.0) {
                    ++nOutOfRange;
                }
                continue;
            }
            const XnJoint& jt = mi.chain.joints[ridx[r]];
            if (abc[r] < jt.minT || abc[r] > jt.maxT) {
                ++nOutOfRange;
            }
        }

        /* ④ **逐点解**（滚动 `prev`）与批量回填**逐位相同** ⇒ 钉住
         *    「块内增量播种」不改变解（分块边界**不是**贪心断点）。 */
        for (int32_t j = 0; j < 6; ++j) {
            one.prev[j] = prev[j];
        }
        XnIkResult oneRes;
        memset(&oneRes, 0, sizeof(oneRes));
        oneRes.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        const XnStatus ost = XnIk_Solve(mach, &mv->pt, &mv->axis, &one, &oneRes);
        if (ost != XN_OK) {
            ++nMismatch;
            if (firstMismatch < 0) {
                firstMismatch = i;
            }
            continue;
        }
        const double want[3] = { oneRes.joints[ridx[0]],
                                 (nRot > 1) ? oneRes.joints[ridx[1]] : 0.0,
                                 (nRot > 2) ? oneRes.joints[ridx[2]] : 0.0 };
        if (memcmp(want, abc, sizeof(want)) != 0) {
            ++nMismatch;
            if (firstMismatch < 0) {
                firstMismatch = i;
            }
        }
        memcpy(prev, oneRes.joints, sizeof(prev));

        /* ⑤ **连续性**：相邻刀位的步长；块缝处（31→32 与 32→33）不得跳变。 */
        if (i > 0) {
            double step = 0.0;
            for (int32_t r = 0; r < nRot; ++r) {
                step += fabs(Wrap180(abc[r] - lastAbc[r]));
            }
            if (step > maxStep) {
                maxStep = step;
                maxStepAt = i;
            }
            if (i == kIkBlockSize || i == kIkBlockSize + 1) {
                if (step > seamStep) {
                    seamStep = step;
                }
            }
        }
        for (int32_t r = 0; r < 3; ++r) {
            lastAbc[r] = abc[r];
        }
    }

    XN_CHECK_EQ(nValid, n);               // 全部刀位都被解出并置位
    XN_CHECK_EQ(nAbcWritten, n);          // 全部刀位的 A/B/C 都与哨兵不同
    XN_CHECK_EQ(nOutOfRange, 0);          // 全部落在对应旋转关节的行程内
    XN_CHECK_EQ(nMismatch, 0);            // 批量 == 逐点（**逐位**）
    XN_CHECK_EQ(firstMismatch, -1);
    XN_CHECK_TRUE(seamStep <= kW3ikSeamStepMaxDeg);   // 块缝不跳变

    XN_NOTE("W3ik[%s] 批量门面：nOk=%d nBad=%d nLocked=%d；回填置位=%d 改写=%d 越界=%d；"
            "批量≠逐点=%d；块缝步长=%.6f 度（上限 %.1f）；全程最大步长=%.6f 度 @第 %d 刀位",
            tag, (int)nOk, (int)nBad, (int)nLocked, (int)nValid, (int)nAbcWritten,
            (int)nOutOfRange, (int)nMismatch, seamStep, kW3ikSeamStepMaxDeg, maxStep,
            (int)maxStepAt);

    XnArena_Destroy(arena);
}

/// W3ik：批量门面的**坏点契约**（机械不可达 ⇒ `nBad > 0` 且返回 `XN_MACH_LIMIT`）。
///
/// @param mach 机床句柄。
/// @param tag  机型标签（仅用于 `XN_NOTE` 的可读输出）。
/// @note ★ **不重复 HEAD 已有覆盖**：HEAD 的 `Unit.IkBatchPathBadPointContract`
///       走的是**明细入口** `XnIkXf_SolvePath` ⇒ **公开门面 `XnIk_SolvePath` 的
///       坏点路径在 HEAD 里零覆盖** ⇒ 本组走门面。
/// @note ⚠️ `IK.h:208-210`：该码**同时覆盖**「不可达」与「超限」⇒ 宿主侧**分不开**
///       ⇒ **只可断言「返回码 + 计数」**，**不可断言「原本几何不可达」**。
void W3ikFacadeBadPointOn(XnHandle mach, const char* tag)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    const int32_t nb = 5;
    const int32_t badIdx = 2;
    XnToolpath* tp2 = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tp2));
    XN_REQUIRE_TRUE(tp2 != nullptr);
    XN_CHECK_STATUS(XnToolpath_Reserve(tp2, nb));
    for (int32_t i = 0; i < nb; ++i) {
        XnMove mv;
        if (i == badIdx) {
            /* 刀尖远超行程（X 轴限 ±500 mm）⇒ 机构不可达 */
            mv = MakeFeedMove(XnVec3{ 100000.0, 0.0, 0.0 }, XnVec3{ 0.0, 0.0, 1.0 });
        } else {
            XnVec3 tip;
            XnAxis axis;
            MakeReachablePose(mach, i, &tip, &axis);
            mv = MakeFeedMove(tip, axis);
        }
        mv.a = kW3ikAbcSentinel;
        mv.b = kW3ikAbcSentinel;
        mv.c = kW3ikAbcSentinel;
        XN_CHECK_STATUS(XnToolpath_Push(tp2, &mv));
    }
    const XnIkOpts opts = BaseIkOpts();
    int32_t bOk = -1;
    int32_t bBad = -1;
    int32_t bLocked = -1;
    const XnStatus bst = XnIk_SolvePath(mach, tp2, &opts, &bOk, &bBad, &bLocked);
    XN_CHECK_STATUS_EQ(bst, XN_MACH_LIMIT);
    XN_CHECK_EQ(bOk, nb - 1);
    XN_CHECK_EQ(bBad, 1);
    XN_CHECK_EQ(bLocked, 0);
    XN_CHECK_EQ(bOk + bBad, nb);
    /* 坏点：`jointValid = 0`（`IK.h:211-213`），且**不得沿用上一组角度**。 */
    const XnMove* bad = nullptr;
    XN_CHECK_STATUS(XnToolpath_At(tp2, badIdx, &bad));
    XN_REQUIRE_TRUE(bad != nullptr);
    XN_CHECK_EQ(bad->jointValid, 0);
    const XnMove* prevGood = nullptr;
    XN_CHECK_STATUS(XnToolpath_At(tp2, badIdx - 1, &prevGood));
    XN_REQUIRE_TRUE(prevGood != nullptr);
    XN_CHECK_TRUE(bad->a != prevGood->a || bad->b != prevGood->b);
    /* 好点：已回填（`jointValid` 置位且 A/B/C 不再是哨兵）。 */
    const XnMove* good = nullptr;
    XN_CHECK_STATUS(XnToolpath_At(tp2, 0, &good));
    XN_REQUIRE_TRUE(good != nullptr);
    XN_CHECK_EQ(good->jointValid, 1);
    XN_CHECK_TRUE(good->a != kW3ikAbcSentinel);
    XN_NOTE("W3ik[%s] 坏点契约：XN_MACH_LIMIT；nOk=%d nBad=%d nLocked=%d；"
            "坏点 jointValid=%d、A/B/C=%.1f/%.1f/%.1f（前一刀位=%.6f/%.6f）",
            tag, (int)bOk, (int)bBad, (int)bLocked, (int)bad->jointValid,
            bad->a, bad->b, bad->c, prevGood->a, prevGood->b);

    XnArena_Destroy(arena);
}
///
/// W3ik：批量门面的**失败契约**单条断言（喂坏值 ⇒ `XN_BAD_PARAM`）。
///
/// @param mach 机床句柄。
/// @param opts  喂进去的选项（**已由调用方改成坏值**）。
/// @param tp    刀路（`a/b/c` 已预置哨兵）。
/// @param snap  刀路**回填前**的逐字节快照。
/// @param n     刀路长度。
/// @param tag   失败原因分组的标签（仅用于 `XN_NOTE`）。
/// @param sample 本次喂入的**具体坏值**名（仅用于 `XN_NOTE`；同一分组的
///               喂值顺序是**确定的** ⇒ 逐条备注可反查是哪一个槽位）。
/// @param checkStatusAndCounts 是否把「返回码 + 三个计数出参」也作为**判据**。
///        ★ **去重**：HEAD 的 `:2566` 已在 **T-T** 上钉过「`tolDeg = NaN` ⇒
///        `XN_BAD_PARAM` ＋ 三个计数哨兵未改写」⇒ ⇒ `tolDeg = NaN` 这一格
///        传 `false` ⇒ **只**判**本组新增**的那一条（刀路**逐字节未改写**；
///        HEAD 的 ⑩b **根本没查刀路**，只有明细入口的 ⑩a 查了）。
void W3ikExpectRejected(XnHandle mach, const XnIkOpts& opts, XnToolpath* tp,
                         const XnMove* snap, int32_t n, const char* tag,
                         const char* sample, bool checkStatusAndCounts)
{
    int32_t nOk = kOutSentinelI32;
    int32_t nBad = kOutSentinelI32;
    int32_t nLocked = kOutSentinelI32;
    const XnStatus st = XnIk_SolvePath(mach, tp, &opts, &nOk, &nBad, &nLocked);
    if (checkStatusAndCounts) {
        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
        /* 三个计数出参**逐个**未被改写（`IK.h:214-218`）。 */
        XN_CHECK_EQ(static_cast<long long>(nOk), static_cast<long long>(kOutSentinelI32));
        XN_CHECK_EQ(static_cast<long long>(nBad), static_cast<long long>(kOutSentinelI32));
        XN_CHECK_EQ(static_cast<long long>(nLocked), static_cast<long long>(kOutSentinelI32));
    }
    /* 刀路**逐字节未改写**（`IK.h:214-218`：失败路径**刀路不被就地回填**）。 */
    int32_t changed = 0;
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(tp, i, &mv) != XN_OK) {
            ++changed;
            continue;
        }
        if (memcmp(mv, &snap[i], sizeof(XnMove)) != 0) {
            ++changed;
        }
    }
    XN_CHECK_EQ(changed, 0);
    XN_NOTE("W3ik 失败契约[%s / %s]：%s；刀路改动条数=%d", tag, sample,
            checkStatusAndCounts ? "XN_BAD_PARAM ＋ 三计数哨兵未改写（已判）"
                                  : "XN_BAD_PARAM ＋ 三计数哨兵未改写（HEAD 已钉 ⇒ 本组不重复判）",
            (int)changed);
}

/// W3ik：批量门面 `XnIk_SolvePath` 的**成功路径**契约（由
/// `Unit.IkBatchPathLongToolpathStackSafety` 调用）。
///
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
/// @note **两台机型**都跑**就地回填**判据：① T-T（双摆台，旋转关节在链首 ⇒
///       `ridx = [0,1]`）；② **T-H（台转 + 头摆，STRADDLE 布局）**——旋转关节
///       **夹在平移块中间** ⇒ `ridx = [0,4]` ⇒ `joints[3]` 是**平移的毫米值**
///       ⇒ 这一台才是 `IK.h:219-221`（「A/B/C 取物理串联序的旋转关节，**不是**
///       `joints[3..5]`」）的**鉴别性**实例（另一台用错了也未必看得出来）。
///       T-H 与 `bench/BenchMain.cpp` 的 K-01 机型**同构** ⇒ 门禁量的就是这台。
/// @note ★ **计数判据只在 T-H 上跑**：HEAD 的 `:1046` 已在 **T-T** 上钉过同一组
///       计数 ⇒ T-T 上不重复（详见 `W3ikFacadeSuccessOn` 的头注）。
void RunSolvePathFacadeContract(XnTestPartition& fx)
{
    XnMachineOpts mTT = TableTableOpts();
    XnHandle machTT = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &mTT, &machTT));
    W3ikFacadeSuccessOn(machTT, "T-T/TABLE_TABLE", /* judgeCounts */ false);

    XnMachineOpts mTH = TableHeadStraddleOpts();
    XnHandle machTH = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &mTH, &machTH));
    W3ikFacadeSuccessOn(machTH, "T-H/TABLE_HEAD", /* judgeCounts */ true);
    /* 坏点契约（公开门面）：HEAD 的坏点用例走**明细入口** ⇒ 门面的坏点路径零覆盖。 */
    W3ikFacadeBadPointOn(machTH, "T-H/TABLE_HEAD");
}

/// W3ik：批量门面 `XnIk_SolvePath` 的**失败契约 / 前置条件**（由
/// `Unit.IkFailureContract` 调用）。
///
/// @param fx 测试夹具（上下文 + 分区；**不**建也不拆——夹具归调用方所有）。
void RunSolvePathFacadeFailureContract(XnTestPartition& fx)
{
    XnMachineOpts m = TableTableOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    /* 刀路：4 条可达 Move；`a/b/c` 预置**哨兵** ⇒ 「刀路逐字节未改写」可被观察。 */
    const int32_t n = 4;
    XnToolpath* tp = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
    XN_REQUIRE_TRUE(tp != nullptr);
    XN_CHECK_STATUS(XnToolpath_Reserve(tp, n));
    for (int32_t i = 0; i < n; ++i) {
        XnVec3 tip;
        XnAxis axis;
        MakeReachablePose(mach, i, &tip, &axis);
        XnMove mv = MakeFeedMove(tip, axis);
        mv.a = kW3ikAbcSentinel;
        mv.b = kW3ikAbcSentinel;
        mv.c = kW3ikAbcSentinel;
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));
    }
    XN_CHECK_EQ(XnToolpath_Count(tp), n);

    /* 刀路的**回填前**快照（逐字节）⇒ 失败后可逐字节比对。 */
    XnMove* snap = nullptr;
    XN_CHECK_STATUS(XN_ARENA_NEW(arena, XnMove, n, &snap));
    XN_REQUIRE_TRUE(snap != nullptr);
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(tp, i, &mv));
        memcpy(&snap[i], mv, sizeof(XnMove));
    }

    /* ── ① `work` 帧的**十二个**分量：任一非有限 ⇒ `XN_BAD_PARAM` ──────
     *   `XnFrame` ＝ 4 个 `XnVec3` ＝ **十二个** double（`Math/Pos.h`）⇒
     *   可当作 `double[12]` **逐槽位**注入（**不写死槽位序** ⇒ 槽位 0..11
     *   覆盖 `origin`/`z`/`x`/`y` 各三分量）。 */
    {
        const NonFiniteSample samples[3] = {
            { "NaN", std::nan("") },
            { "+Inf", HUGE_VAL },
            { "-Inf", -HUGE_VAL }
        };
        for (int32_t slot = 0; slot < 12; ++slot) {
            for (int32_t s = 0; s < 3; ++s) {
                XnIkOpts bad = BaseIkOpts();
                /* 一个**已给出**的工件系（`work.z` 非零 ⇒ 非「未给」） */
                bad.work.origin = XnVec3{ 0.0, 0.0, 0.0 };
                bad.work.z = XnVec3{ 0.0, 0.0, 1.0 };
                bad.work.x = XnVec3{ 1.0, 0.0, 0.0 };
                bad.work.y = XnVec3{ 0.0, 1.0, 0.0 };
                double raw[12];
                memcpy(raw, &bad.work, sizeof(raw));
                raw[slot] = samples[s].value;
                memcpy(&bad.work, raw, sizeof(raw));
                W3ikExpectRejected(mach, bad, tp, snap, n, "work 帧分量非有限",
                                   samples[s].name, /* checkStatusAndCounts */ true);
            }
        }
    }

    /* ── ② `tolDeg` 非有限（NaN / ±Inf）⇒ `XN_BAD_PARAM` ────────────── */
    {
        const NonFiniteSample samples[3] = {
            { "NaN", std::nan("") },
            { "+Inf", HUGE_VAL },
            { "-Inf", -HUGE_VAL }
        };
        for (int32_t s = 0; s < 3; ++s) {
            XnIkOpts bad = BaseIkOpts();
            bad.tolDeg = samples[s].value;
            /* ★ **去重**：HEAD 的 `:2566` 已在 **T-T** 上钉过「`tolDeg = NaN` ⇒
             *   `XN_BAD_PARAM` ＋ 三个计数哨兵未改写」⇒ ⇒ **NaN 这一格只判本组
             *   新增的那一条**（刀路**逐字节未改写** —— HEAD 的 ⑩b 根本没查刀路，
             *   只有明细入口的 ⑩a 查了）；`±Inf` 两格 HEAD **零覆盖** ⇒ 三条全判。 */
            const bool headAlreadyCovers = (s == 0);      // ← NaN
            W3ikExpectRejected(mach, bad, tp, snap, n, "tolDeg 非有限", samples[s].name,
                               !headAlreadyCovers);
        }
    }

    /* ── ③ `prev[]` 非有限（`nPrev == nJoints` ⇒ 真被读）⇒ `XN_BAD_PARAM` ──
     *   ⚠️ 公共头的 `XnIk_SolvePath` @note **只列了** `tolDeg` 与 `work` 帧
     *   十二个分量；`prev[]` 属 D-94「**不读 ⇒ 不判**」的**被读数组**路径
     *   （`SolvePathCore` 的 `PrevFinite`）⇒ 本段钉的是**实测行为**。 */
    {
        const NonFiniteSample samples[3] = {
            { "NaN", std::nan("") },
            { "+Inf", HUGE_VAL },
            { "-Inf", -HUGE_VAL }
        };
        for (int32_t s = 0; s < 3; ++s) {
            XnIkOpts bad = BaseIkOpts();
            bad.nPrev = 5;                 // == T-T 链的关节数 ⇒ `prev` 真被读
            for (int32_t j = 0; j < 6; ++j) {
                bad.prev[j] = 0.0;
            }
            bad.prev[0] = samples[s].value;
            W3ikExpectRejected(mach, bad, tp, snap, n, "prev[] 非有限", samples[s].name,
                               /* checkStatusAndCounts */ true);
        }
    }

    /* ── ④ 版本头不符（`opts->structSize`）⇒ `XN_BAD_PARAM` ──────────── */
    {
        XnIkOpts bad = BaseIkOpts();
        bad.structSize = static_cast<int32_t>(sizeof(XnIkOpts)) - 4;
        W3ikExpectRejected(mach, bad, tp, snap, n, "opts 版本头不符", "structSize-4",
                           /* checkStatusAndCounts */ true);
    }

    /* ── ⑤ `tp == nullptr` ⇒ `XN_BAD_PARAM`（三计数出参未改写）────────── */
    {
        int32_t nOk = kOutSentinelI32;
        int32_t nBad = kOutSentinelI32;
        int32_t nLocked = kOutSentinelI32;
        XN_CHECK_STATUS_EQ(XnIk_SolvePath(mach, nullptr, nullptr, &nOk, &nBad, &nLocked),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(static_cast<long long>(nOk), static_cast<long long>(kOutSentinelI32));
        XN_CHECK_EQ(static_cast<long long>(nBad), static_cast<long long>(kOutSentinelI32));
        XN_CHECK_EQ(static_cast<long long>(nLocked), static_cast<long long>(kOutSentinelI32));
    }

    /* ── ⑥ `opts` 与三个计数出参**可空** ⇒ 正常解算并回填 ────────────── */
    {
        XnToolpath* tp2 = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tp2));
        XN_REQUIRE_TRUE(tp2 != nullptr);
        XN_CHECK_STATUS(XnToolpath_Reserve(tp2, n));
        for (int32_t i = 0; i < n; ++i) {
            XnVec3 tip;
            XnAxis axis;
            MakeReachablePose(mach, i, &tip, &axis);
            XnMove mv = MakeFeedMove(tip, axis);
            mv.a = kW3ikAbcSentinel;
            mv.b = kW3ikAbcSentinel;
            mv.c = kW3ikAbcSentinel;
            XN_CHECK_STATUS(XnToolpath_Push(tp2, &mv));
        }
        const XnStatus st = XnIk_SolvePath(mach, tp2, nullptr, nullptr, nullptr, nullptr);
        XN_CHECK_STATUS(st);
        int32_t nFilled = 0;
        for (int32_t i = 0; i < n; ++i) {
            const XnMove* mv = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(tp2, i, &mv));
            if (mv->jointValid == 1 && mv->a != kW3ikAbcSentinel &&
                mv->b != kW3ikAbcSentinel) {
                ++nFilled;
            }
        }
        XN_CHECK_EQ(nFilled, n);
        XN_NOTE("W3ik 可空出参：opts=nullptr 且三计数=nullptr ⇒ XN_OK；回填 %d/%d 条",
                (int)nFilled, (int)n);
    }

    /* ── ⑦ 空刀路（0 条 Move）⇒ `XN_OK` ＋ 三个计数全 0 ──────────────── */
    {
        XnToolpath* tp3 = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tp3));
        XN_REQUIRE_TRUE(tp3 != nullptr);
        int32_t nOk = -1;
        int32_t nBad = -1;
        int32_t nLocked = -1;
        XN_CHECK_STATUS(XnIk_SolvePath(mach, tp3, nullptr, &nOk, &nBad, &nLocked));
        XN_CHECK_EQ(nOk, 0);
        XN_CHECK_EQ(nBad, 0);
        XN_CHECK_EQ(nLocked, 0);
    }

    XnArena_Destroy(arena);
}

}  // namespace
