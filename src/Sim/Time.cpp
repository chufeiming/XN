/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Time.cpp
 *  模块:   sim（L9 仿真与验证） / time（工时与节拍）
 *  职责:   切削 / 空切 / 快移 / 换刀 / 定向 / 定位稳定六段工时链的核算与恒线速进给反算
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **工时是报价与排程的输入，不是事后统计**（10 篇 §1）。故本层把工时拆成
 *      可逐段核对的链：切削（含空切）+ 换刀 + 定向 + 快移 + 定位稳定。少算一段
 *      不会让程序跑错，但会让报价系统性偏低——而报价偏低的代价要到车间才结算。
 *
 *      **本层是真做，不是桩**：工时链全部由刀路 IR 的事件与长度、机床的限位与
 *      稳定时间、刀具与主轴的封顶参数**算出来**，不依赖任何真实几何 ⇒ XK 未
 *      接入**不影响**本层的可用性。（与 `Sim.cpp` / `Clash.cpp` 的诚实桩口径
 *      不同：那两个入口缺的是**几何判定**能力，工时链不缺。）
 *
 *      **恒线速段的实际进给必须反算，不能用名义进给**（10 篇 §6）。恒线速指令
 *      的名义进给按**请求转速**算出，而请求转速可能被 `rpmMax`（刀具策略上限或
 *      机床主轴上限）封顶；封顶后机床实际跑的是更低的转速、更低的进给，若仍按
 *      名义进给算时间，**该段工时被系统性低估**——低估幅度与封顶比例成正比。
 *      故本层把"实际进给"做成**独立可测的纯函数**（`XnSimTime_EffectiveFeed`），
 *      并给出被封顶的 Move 计数（`nSpeedCapped`）——低估值必须可被看见。
 *
 *      **空切判定的权威在材料模块，本层只提供接缝**：是否切到材料要问体素场，
 *      而体素场由去除 / 材料模块拥有。故本层以回调（`XnSimAirCutProbe`）接入，
 *      **不**反向依赖材料模块——依赖方向只向下，且两个模块可以各自独立落地。
 *      回调为空时本层**不区分**空切（全部计入切削段），**不得**因此报错。
 *
 *      **检出问题 ≠ 执行失败**：本层不产出任何问题分类，只产出工时数字；"空切"
 *      在本层是**工时链的一个分段**，不是错误码（10 篇 §6 的空切/切削分列口径）。
 *
 *      **进给倍率必须有限**（D-89 ③）：`feedOverride` 非有限（NaN / ±Inf）时，
 *      旧入口 `XnSimTime_EffectiveFeed`（返回 `double`，**无错误码通道**）
 *      **返回 NaN 并发一条诊断**。理由：`+Inf` 过去返回 `inf` ⇒
 *      `段长/inf = 0` ⇒ **工时被静默算成 0**——0 是一个"看起来合理"的错数，
 *      它会进报价与排程，代价到车间才结算；NaN 则沿时间累加一路传到总工时
 *      ⇒ **总量显式失真**（一看就知道坏），符合 D-44/D-48/D-59"宁可说不知道，
 *      不可说没有"。**不得**把非有限倍率夹成 1.0（掩盖问题）或 0.0（零进给 =
 *      机床不动，风险不低于 NaN）——两种做法均已被 D-89 ③ 明文否决。
 *
 *      **本层有诊断落点**（`XnDiag_Record`，L0 Core 的既有设施，非本层自造）：
 *      旧入口**没有**状态码通道，诊断是它唯一的报告出口；新入口
 *      `XnSimTime_EffectiveFeedEx`（只追加，返回 `XnStatus`）以状态码报告，
 *      **不再**重复发诊断（状态码即报告，避免同一件事两条通道各报一次）。
 *      `XnSimTime_Compute` 在**倍率归一之后**只发**一条**诊断（倍率是全局
 *      入参，逐 Move 发会把诊断环形缓冲冲掉，见 `XN_DIAG_MAX_RECORDS`）。
 *
 *      **刀具直径必须有限**（D-94 第三类浮点入参，W62）：`tool` 是**结构体
 *      指针** ⇒ 浮点藏在签名之外。恒线速段的进给反算读 `tool->dia`
 *      （`f_rpm = π·D·n/1000`）⇒ 非有限时 `tool->dia > 0.0` 恒 false ⇒
 *      **封顶判据被静默跳过**（退化为名义进给 ⇒ 该段工时被系统性低估 ⇒
 *      进报价与排程）。旧入口沿 D-89 ③ 的既定口径"非有限 ⇒ 返回 NaN"（无
 *      错误码通道）；新入口 `…Ex` 报 `XN_BAD_PARAM` 且**不改写出参**。
 *      `XnTool` 的其余 13 个 `double` 本层**不读** ⇒ 不拒（不误拒）。
 *
 *      **Move 载荷侧的浮点也必须有限**（D-94 第三类浮点入参，W70）：`mv->feed` /
 *      `mv->rpm` / `mv->rpmMax` 是**刀路 IR 的载荷**（本层只读、不拥有）⇒
 *      浮点藏在签名之外 ⇒ 非有限时的后果与 `tool->dia` **同一类**：
 *        · `mv->feed = +Inf` ⇒ 旧行为返回 `inf` ⇒ `段长/inf = 0` ⇒ **工时被
 *          静默算成 0**（D-89 ③ 要消灭的那个错数）；`NaN` ⇒ `fNom <= 0.0` 恒假
 *          ⇒ 进给为 NaN ⇒ 下游 `feed > kTimeEps` 恒假 ⇒ 该段**不参与切削**；
 *        · `mv->rpm` / `mv->rpmMax` 非有限 ⇒ 恒线速封顶判据被**静默跳过**
 *          （`n > cap` / `cap > 0.0` 恒假）⇒ 实际进给退化为名义进给 ⇒ 该段
 *          工时被**系统性低估**。
 *      旧入口**无错误码通道** ⇒ 沿 D-89 ③ 的既定口径**返回 NaN**（并发一条
 *      诊断）；新入口 `…Ex` 报 `XN_BAD_PARAM` 且**失败不改写出参**。
 *
 *      **其余三项全局浮点入参也必须有限**（W70）：`opts->rapidOverride` /
 *      `opts->rapidRateMmPerMin` / `opts->toolChangeSec` / `opts->orientSec`
 *      与 W55 修掉的 `feedOverride` **同类、同入口、同语义** ⇒ **沿用同一
 *      口径**：逐项**各发一条诊断** + **相应工时显式 NaN**（不夹 0、不夹 1.0）。
 *      逐项各一条的理由：倍率 / 速率是**全局**入参，逐 Move 发会把诊断环形
 *      缓冲（`XN_DIAG_MAX_RECORDS`）冲掉，真正的告警反被挤掉。
 *
 *      **刀具侧诊断在 `Compute` 里上提到调用级**（W74 裁决 ③）：`tool` 是
 *      **每次调用一个**的入参（`opts->tool` 句柄 ⇒ `XnTool_Ask` 取一次），
 *      **不是逐 Move 的** ⇒ `tool->dia` 非有限时**每次调用发一条**诊断，
 *      **不是逐 Move 一条**。理由：一条刀路上百万条 Move ⇒ 逐 Move 发会把
 *      诊断环形缓冲**冲掉** ⇒ 真正的告警被挤掉 ⇒ **诊断通道整体失效**（比多发
 *      几条诊断坏得多）。口径与 W70 对全局入参定的「**全局入参 ⇒ 一条诊断**」
 *      **一致**。⚠️ **判据与错误码一字不动**：非有限 ⇒ 同一后果（旧入口仍返回
 *      **NaN**、`…Ex` 仍报 **`XN_BAD_PARAM`**）；改的只是**诊断的发出频率**。
 *      ⇒ 实现上：公共入口 `XnSimTime_EffectiveFeed` 仍**逐次**发它的诊断（它
 *      没有状态码通道，诊断是它唯一的出口）；`XnSimTime_Compute` 改用**共用
 *      内核**并**关闭刀具侧诊断**，在**调用级**自己发那**一条**。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **`capped` 的口径歧义**：`Time.h` 的 @note 写"capped 置位 ⟺ f < f_nom"，
 *         而同头的结构体字段写"**因封顶而降速**的 Move 数"。二者只在"进给倍率
 *         < 1"时分歧（倍率缩小也会让 f < f_nom，但与封顶无关）。本实现取**后者**：
 *         `capped` ⟺ 恒线速封顶把进给压低（**进给倍率不参与该判定**）。理由：
 *         门面 `XnSimReport.nSpeedCapped` 的语义是"因主轴转速封顶导致进给被
 *         下调"，且与 W23b 的 `Sim.cpp` 同口径——两个模块对同一批 Move 必须给
 *         同一答案。待裁：把 `Time.h` 的 @note 写死为"封顶前/后"口径。
 *      ② **进给 / 快移倍率的缺省来源歧义**（**W153 / D-183 ① 已裁定**）：`XnMachine
 *         .feedOverride` / `rapidOverride` 的字段注释曾是"倍率**上限**"，而 `Time.h`
 *         的选项注释是"0 = 用机床默认"——"上限"与"默认值"不是一回事。**D-183 ① 已
 *         裁定：「上限」语义作废**（全仓**无任何判据读"上限"**）⇒ 机床字段 =
 *         **默认倍率因子**（1.0 = 100%）；本实现取"选项优先，为 0 时取机床值，机床值
 *         也 <= 0 时取 1.0"，并把机床值当**倍率因子**用（而非上限裁剪）——与该裁定
 *         **一致**。**写入面**：`XnMachine_SetOverride`（`Machine.h`；值域 = 有限
 *         且 > 0 ⇒ 机床默认倍率**恒为正因子**）。
 *         ⚠️ **W153 / D-187 ① 登记（层级职责之别，不是口径矛盾）**：本层的
 *         `opts->feedOverride <= 0` = **取机床默认**（`Time.h` 的既有承诺；
 *         `Compute` / `ComputeStations` **自带** `opts->mach` ⇒ 物理上**能**读机床
 *         默认），而**门面** `XnSim_Run` / `XnSim_RunStations` 在 W153 后**先解析**
 *         出最终因子再下传 ⇒ 两侧在 `<= 0` 格**逐位同款**（**不再分叉**，D-187 ①：
 *         负数与 0 **同义**，都取机床默认）。
 *         ⚠️ **但纯函数族不同**：`XnSimTime_EffectiveFeed` / `…Ex` **无机床句柄**
 *         ⇒ 其倍率实参 `0` = **不额外缩放**（`Time.h` 的既有注释）⇒ 该族**不参与**
 *         回落（**物理上无法**）⇒ 由**负责人**在 `Time.h` 逐入口写明（**公共头
 *         路权**，本组不碰）。
 *      ③ **钻孔段是否计入切削由开关决定**：`countDrillAsCut` 为 0 时钻孔段
 *         **不计入** `nCutMoves` / `cutLength` / `cutTimeSec`（但 `nDrillMoves`
 *         仍如实给出）。本实现让"切削 Move 数"与"贡献切削长度的 Move 集合"
 *         **恒等**，避免出现"计数算作切削、长度却不计"的错账。
 *      ④ **换刀 / 定向时间无机床字段**：`XnMachine` / `XnAtc` 没有换刀时间与
 *         定向时间字段（01 篇 §11 缺口清单）⇒ 由 `opts->toolChangeSec` /
 *         `opts->orientSec` 提供，缺省 0（**不计**）。此时 `nToolChanges` 仍
 *         如实给出次数——**不得**把 0 读成"不换刀"。
 *      ⑤ **弧长取近似**：圆弧段长按"半径 × 方位角小角差"算（整圆取 2π），
 *         摆线段取弦长（IR 未携带摆线幅度）。这是 10 篇 §2 "统计量对离散误差
 *         不敏感"的授权口径；`Sim.cpp` 的门面时间轴用**同一套**算法，两处
 *         必须给出同一个数。
 *      ⑥ **段长辅助函数与 `Sim.cpp` 重复**：L9 内部无共享私有头的机制（公共头
 *         冻结，私有头不在本组归属内）⇒ 本文件复制了同一套段长/弧长算法。
 *         两处必须逐位一致；改动其一必须同步另一（登记待裁：把段长算法提到
 *         L9 的公共头或一个内部头）。
 *      ⑦ ~~旧入口对非有限的 `mv->feed` 仍原样返回~~（**W70 已闭合**）：本缺口
 *         由 W70 补齐——`mv->feed` / `mv->rpm` / `mv->rpmMax` 非有限时，旧入口
 *         **返回 NaN**（并发一条诊断）、新入口 `…Ex` 报 `XN_BAD_PARAM`（失败不改
 *         写出参），口径与 `feedOverride` / `tool->dia` **同源**。IR 写入门侧
 *         另有 `XnToolpath_Push` 的 `sMoveFinite`（拒非有限的 `feed` / `rpm` /
 *         `rpmMax`）⇒ 本层的守卫是**读边界**上的纵深防御（对绕过 IR 直接构造
 *         `XnMove` 的调用方可见）。
 *      ⑧ **`Compute` 对非有限有效进给把该段工时传播为 NaN**：无论来源是倍率
 *         （缺口外的本轮修复）还是 `mv->feed`（缺口 ⑦），**有效进给非有限 ⇒
 *         该段工时未知 ⇒ 传播 NaN**，**不得**夹 0（`len/inf = 0` 即"静默低估"，
 *         正是 D-89 ③ 要消灭的那个错数）。总工时因此为 NaN ⇒ **这份工时不可
 *         用于报价**——这是**修正**（显式失真）而不是回归。
 *      ⑨ **逐工位入口的 `@retval` 未列句柄类错误**（W146 登记的契约缺口）——
 *         **已由负责人关闭（D-178 之后的 rev8，2026-10-21）**：
 *         现象——`XnSimTime_ComputeStations` 的公共头 `@retval` 只列了
 *         `XN_OVERFLOW` 与 `XN_BAD_PARAM`，但本实现**与 `XnSimTime_Compute`
 *         同款**传播 `XN_WRONG_PARTITION`（句柄属别的分区）与 `XN_STALE_HANDLE`
 *         （句柄悬空）。依据——公共头 `include/XN/Sim/Time.h` 的新入口
 *         `@retval` 段（**负责人逐字指定，措辞不许自改**）+ `XnSimTime_Compute`
 *         的既有 `@retval` 口径。处置——**本波按资料写**（实现与整条入口**同款**，
 *         公共头的 `@retval` 一字未改）；**负责人随后在公共头 rev8 补齐了这两条
 *         `@retval`（新入口与既有入口同款）** ⇒ 缺口关闭。⚠️ **这是负责人派工单里
 *         的规格遗漏**（逐字指定的 `@retval` 只列了两条）⇒ 已登记在 23 篇 D-180。
 *      ⑩ **“只取工位数”模式不读机床 / 刀具**（W146 的**刻意**取舍）——
 *         **负责人已裁定：维持**（D-180）：
 *         现象——`buf == NULL` 时本入口只做**数工位**这一遍（`XN_OK` + `*n`
 *         = 工位数），**不**读 `opts->mach` / `opts->tool` ⇒ 该模式**不产生**
 *         句柄类错误（`XN_WRONG_PARTITION` / `XN_STALE_HANDLE`）。依据——同
 *         `XnSimReport_Serialize` 的“长度查询”口径（`buf == NULL` ⇒ 只给长度）。
 *         处置——**刻意且维持**：工位数只依赖刀路（与句柄无关）⇒ 容量查询**不该**被
 *         句柄问题挡住 ⇒ **两模式失败口径不同**这件事已写进**公共头注记**（调用方
 *         可见）⇒ 缺口转为「已裁定的刻意差异」。待裁——若将来要求“两种模式失败口径
 *         完全一致”，则“只取工位数”也须先做句柄校验（本实现会因此多报错）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/diag、math/pos、tool/tool、
 *           machine/machine、motion/toolpath、sim/sim、sim/time
 *  导出:   XnSimTime_EffectiveFeed、XnSimTime_EffectiveFeedEx、XnSimTime_Compute、
 *           XnSimTime_ComputeStations
 *  不变量: `totalTimeSec` == 切削（含空切）+ 换刀 + 定向 + 快移 + 定位稳定；
 *          `materialCutTimeSec` + `airCutTimeSec` == `cutTimeSec`；
 *          切削与空切的 Move 数之和 == 参与判读的 Move 数；
 *          实际进给恒 > 0 当且仅当该 Move 参与切削（**有限**进给口径；非有限
 *          进给 ⇒ 该 Move 的工时未知 ⇒ NaN，见缺口 ⑧）；
 *          遍历按 Move 序号升序
 *  线程:   ctx-confined（只读刀路；结果与串行逐位一致，见 P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev10 **W173：「切削类」判据提到层内内部头
 *                    `src/Sim/CutKind.h`（**零行为变化**）**——本文件复制的
 *                    `sIsCutKind` **一份**拷贝（与 `src/Sim/Sim.cpp` 的
 *                    `sIsCutting` / `src/Sim/Material.cpp` 的 `sIsCutKind`
 *                    **逐 case 相同**）收敛为**一份**实现 ⇒ 三处**不可能**再分叉
 *                    （抄三份必然分叉，分叉后"门面的工时"与"工时的工时"对不上 ⇒
 *                    宿主拿到两个矛盾的数，而**没有任何机制**会报出来）。
 *                    ① **case 集合与判定顺序一字未改**（白名单 = {`FEED`, `ARC`,
 *                    `HELIX`, `TROCHOID`, `LEAD_IN`, `LEAD_OUT`, `DRILL`}）⇒
 *                    **零行为变化**；**`XN_MOVE_ARC_MORPH` 仍刻意排除**（只动 axis
 *                    不动 pt ⇒ 不参与材料去除；D-197 ③ 已裁定以本层为**唯一权威**）。
 *                    ② 本文件**本地**的 `sEnumRaw` **保留不动**（它还服务
 *                    `speedMode` / `kind` 的其余按位取值点）⇒ **不扩大**改动面。
 *                    ③ 公共头（`include/` 目录）**一字未动** ⇒ **零 ABI**。
 *      2026-10-21  rev9  **W167（执行契约缺口 ⑥ / 台账 D-174 ⑥）：段长 / 弧长算法
 *                    提到层内内部头 `src/Sim/SegmentLength.h`**——本文件复制的
 *                    `sDist` / `sAzimuthDeg` / `sArcLength` / `sSegmentLength`（与
 *                    `src/Sim/Sim.cpp` / `src/Sim/Material.cpp` **逐份相同**）收敛为
 *                    **一份**实现 ⇒ 三处**不可能**再分叉；`kTwoPi` / `kRadToDeg` /
 *                    `kDegToRad` **随算法同迁**（**值的字面量一字不改** ⇒ 逐位不变）。
 *                    ⇒ **本文件头契约缺口 ⑥ 由此闭合**（"两处必须逐位一致；改动其一
 *                    必须同步另一" ⇒ 从此**改一处即改全部**）。**零行为变化**。
 *      2026-10-21  rev8  **W153 / D-183 ① / D-187 ①：**只改注释**——把文件头缺口 ②
 *                    的"歧义**待裁**"更新为**已裁定**（「上限」语义作废 ⇒ 机床字段 =
 *                    默认倍率**因子**；写入面 = `XnMachine_SetOverride`），并登记
 *                    **门面 vs 直调**在 `<= 0` 格上**逐位同款**（D-187 ①：负数与 0
 *                    同义、**不再分叉**），同时标出**纯函数族**
 *                    （`XnSimTime_EffectiveFeed` / `…Ex`，无机床句柄 ⇒ `0` = 不缩放）
 *                    **不参与**回落（该说明由**负责人**在 `Time.h` 补写）。
 *                    **本层代码与签名一字未改**（追加裁定 ②：时间层"一个字都不改"）
 *                    ⇒ **工时数值零变化**。
 *      2026-10-21  rev7  **W146 / D-174 裁①：追加逐工位工时入口**
 *                     `XnSimTime_ComputeStations`（**只追加**、零 ABI 破坏）：形态是
 *                     **引擎侧单遍累加 + 按工位归属** ⇒ **一次遍历整条刀路**，把每条
 *                     Move 的段工时记到它**所属的工位**上 ⇒ **不丢任何段**（宿主侧
 *                     切片会丢掉被切那条段首条 Move 的**整条**工时，D-174 实测）。
 *                     为此把 `Compute` 的**归一**（`sPrepareTime`）、**主循环**
 *                     （`sAccumulateTime`）与**后处理**（`sDeriveTotals`）提成**内部
 *                     函数**，**整条**与**逐工位**两个入口**共用同一套算法** ⇒ 两模式
 *                     **同一段 Move 的工时贡献逐位相等**（硬要求，不是"两套近似"）。
 *                     **整条模式的产出逐位不变**：与 **git HEAD 的 pristine 实现**
 *                     做 **A/B 逐位对照**（同一输入两条实现各算一次 ⇒ 整份
 *                     `XnSimTimeBreakdown` **memcmp 逐字节比较**，6 个场景全一致；
 *                     证据见 `build/wave/w146_ab_compare.cpp`）⇒ 该对照**真的抓到
 *                     了一处重构缺陷**（`avgActualFeed` 漏了 `feedSampleUnknown
 *                     ⇒ NaN` 的覆盖 ⇒ 非有限进给时它给出 0.0 = "平均进给是 0"）
 *                     ⇒ **已修**并补了回归断言。
 *                     工位划分判据与门面 `src/Sim/Sim.cpp` **共用同一份实现**
 *                     （层内内部头 `src/Sim/StationIndex.h`）⇒ 两侧**不可能**分叉。
 *      2026-10-20  rev6  **清掉「读枚举判越界」UB**（W73 待裁① 的上游侧）：本文件
 *                     读 `XnMove` 的枚举字段（`kind` / `speedMode`）一律改**按位
 *                     取值**（`sEnumRaw`）+ **按整数值**判；按值枚举形参
 *                     `sIsCutKind` 改取 `const XnMoveKind&` ⇒ 调用点不再触发
 *                     lvalue-to-rvalue 转换。**判据与错误码一字不动**（越界取值
 *                     走既有 `default` 分支 ⇒ 确定性、与 pristine 的可观测行为
 *                     逐位相同）；写入门侧的**值域收口**在 `src/Motion/Toolpath.cpp`
 *                     （`XnToolpath_Push` 新增守卫 ⇒ IR 里不出现越界枚举）。
 *      2026-10-20  rev5  W74 裁决③：把 `Compute` 的**刀具侧**非有限判据
 *                     **上提**到**调用级**——`tool->dia` 非有限时**每次调用发
 *                     一条**诊断（**不是逐 Move 一条**）：`tool` 是每次调用一个
 *                     的入参 ⇒ 与 W70 的「全局入参 ⇒ 一条诊断」口径一致；
 *                     逐 Move 发会把诊断环形缓冲冲掉 ⇒ 真正的告警被挤掉。
 *                     **判据与错误码一字不动**（旧入口仍返回 NaN、`…Ex` 仍报
 *                     `XN_BAD_PARAM`）——改的只是**诊断的发出频率**。实现上把
 *                     旧入口的守卫体提成**共用内核** `sEffectiveFeedGuarded`
 *                     （`reportToolDia` 控制刀具侧诊断），公共入口传 `true`、
 *                     `Compute` 传 `false` 并在调用级自己发那一条。
 *      2026-10-20  rev4  W70：补齐 L9 工时层的**浮点入参守卫**（D-94 第三类）——
 *                     ① Move 载荷侧（`mv->feed` / `mv->rpm` / `mv->rpmMax`）：
 *                     旧入口非有限 ⇒ 返回 NaN 并发诊断；`…Ex` ⇒ `XN_BAD_PARAM`
 *                     （失败不改写出参）；② `XnSimTimeOpts` 的其余四项
 *                     （`rapidOverride` / `rapidRateMmPerMin` / `toolChangeSec` /
 *                     `orientSec`）：沿 W55 的 `feedOverride` 同口径——逐项各发
 *                     **一条**诊断 + 相应工时**显式 NaN**
 *      2026-10-20  rev3  W62：刀具侧（`tool->dia`）浮点入参——旧入口非有限 ⇒
 *                     返回 NaN（D-89 ③ 同口径）；`…Ex` ⇒ `XN_BAD_PARAM`（D-94）
 *      2026-10-20  rev2  W55：进给倍率有限性判据（D-89 ③）——旧入口非有限
 *                     ⇒ 返回 NaN 并发诊断；只追加 `XnSimTime_EffectiveFeedEx`
 *                     （非有限 ⇒ `XN_BAD_PARAM`，失败不改写出参）；`Compute`
 *                     把非有限有效进给的段工时显式传播为 NaN（不夹 0）
 *      2026-10-20  rev1  初版（L9 仿真实现组：工时链核算 / 恒线速进给反算）
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"

/* **层内内部头**（工位划分的**唯一**判据实现；**非公共头** ⇒ 不进 ABI 面）：
   用**尖括号**是因为 `src/` 已在各层目标的私有 include 路径上（`CMakeLists.txt`
   的 `target_include_directories(... PRIVATE .../src)`）⇒ 路径与 CWD 无关；
   尖括号写法**不进入** `tools/lint.py` 的 L001 引号 include 扫描（该规则只管
   **公共头路径前缀**白名单）⇒ 公共头的引用路径**一个未改**。 */
#include <Sim/StationIndex.h>

/* **层内内部头**（段长 / 弧长算法的**唯一**实现；**非公共头** ⇒ 不进 ABI 面）：
   公共工时层与门面侧（`src/Sim/Sim.cpp`）、材料侧（`src/Sim/Material.cpp`）
   **共用同一份**段长算法 ⇒ 三处**不可能**分叉（W167；执行本文件头契约缺口 ⑥）。
   同样用**尖括号**（理由同上：路径与 CWD 无关，且不进 lint / depscan 的引号
   include 扫描）。 */
#include <Sim/SegmentLength.h>

/* **层内内部头**（「切削类」判据的**唯一**实现；**非公共头** ⇒ 不进 ABI 面）：
   公共工时层与门面侧（`src/Sim/Sim.cpp`）、材料侧（`src/Sim/Material.cpp`）
   **共用同一份**切削类判据 ⇒ 三处**不可能**再分叉（W173）。同样用**尖括号**
   （理由同上：路径与 CWD 无关，且不进 lint / depscan 的引号 include 扫描）。 */
#include <Sim/CutKind.h>

#include <cmath>
#include <cstdio>
#include <limits>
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

// ── 常量（`kTwoPi` / `kRadToDeg` / `kDegToRad` **已搬到**层内内部头
// `src/Sim/SegmentLength.h`——它们**只**服务于段长 / 弧长算法 ⇒ 随算法同迁）────
constexpr double kPi = 3.14159265358979323846;       ///< π
constexpr double kLenEps = 1.0e-9;                    ///< 段长判零容差（mm）
constexpr double kTimeEps = 1.0e-12;                  ///< 时间判零容差（s）
constexpr double kMinToSec = 60.0;                    ///< 分钟 → 秒

// ── 静默 NaN（**唯一的"不知道"载体**）────────────────────────────────────────
//
// 口径：D-89 ③ 裁定的"非有限倍率 ⇒ 返回 NaN"。用 `quiet_NaN()` 而非 `0.0/0.0`：
// 后者是常量折叠下的除零（编译器可能告警，且在常量上下文中直接是错误），
// 前者是**标准库定义的合规写法**（无告警、无未定义行为）。
double sNaN()
{
    return std::numeric_limits<double>::quiet_NaN();
}

// ── 该 Move 是否为**切削类**（**口径已收敛为一份**）──────────────────────────
//
// ⚠️ **W173：本地实现已删除** ⇒ 本文件的切削类判定改用层内内部头
// `src/Sim/CutKind.h` 的 `xn_sim_cut::IsCutKind`（**唯一**实现）⇒ 公共工时层、门面
// （`src/Sim/Sim.cpp`）与材料层（`src/Sim/Material.cpp`）**三处共用一份** ⇒
// **分叉不可能**再发生（同款机制：`src/Sim/SegmentLength.h` / W167）。
//
// **判据一字未改**（白名单）：`FEED` / `ARC` / `HELIX` / `TROCHOID` / `LEAD_IN` /
// `LEAD_OUT` / `DRILL` ⇒ 切削类；其余 ⇒ 非切削类。
// ⚠️ **`XN_MOVE_ARC_MORPH` 刻意排除**（只动 axis 不动 pt ⇒ **不参与材料去除**）——
// D-197 ③ 已裁定以本层 `XnSimTime_Compute` 为**唯一权威**（W168 据此把门面的旧
// 「排除法」改为**白名单**）；本波**不**再改动该口径。
// **与公共契约面的关系**：公共头 `XN/Sim/Time.h` 的 `nCutMoves` 明写**含**
// `LEAD_IN` / `LEAD_OUT` / `DRILL` ⇒ 本判据与该契约**逐项一致**（`ARC_MORPH`
// 不在其列）。
//
// ⚠️ **`DRILL` 的"有效切削归类"另受选项控制**（`sAccumulateTime` 里
// `cutMove = drill ? (countDrillAsCut != 0) : sIsCutKind(...)`）⇒ **判据**本身
// 恒把 `DRILL` 判成切削类，而**是否计入工时**由**调用方选项**决定（默认 1 ⇒
// 默认配置下与门面 / 材料层**同款**）——那是**选项**，不是判据分叉。
//
// ⚠️ **形参取 const 引用**（共享实现）⇒ 调用点**不触发** lvalue-to-rvalue 转换
// （读越界的枚举对象本身即 UB，D-109 ③）；函数体内部再按位取值。

// ── 快移速率：机床 `limit.rapidMax` 的**各线性轴最小值**（保守取值）────────
//
// 无机床（或机床无有效快移限位）时返回 0 —— 调用方据此判定"快移工时不可算"，
// **不用任何假定的快移速度糊一个数出来**（与 `Sim.cpp` 同口径）。
double sRapidRate(const XnMachine* mach)
{
    if (mach == nullptr) {
        return 0.0;
    }
    double rate = 0.0;
    const int32_t nJ = mach->chain.nJoints;
    for (int32_t i = 0; i < nJ; ++i) {
        if (mach->chain.joints[i].type != XN_JOINT_LINEAR) {
            continue;  // 旋转轴单位为度/分，不参与
        }
        const double v = mach->limit.rapidMax[i];
        if (v <= 0.0) {
            continue;
        }
        if (rate <= 0.0 || v < rate) {
            rate = v;
        }
    }
    return rate;
}

// ── 把一条空切记录并入"最严重前 N 条"（按长度降序；同长保留先到者）──────────
//
// 确定性：插入位置由长度**严格大于**决定 ⇒ 同长时先到者留在前面，遍历序变化
// 不会改出不同的表（见 P6）。
void sInsertTopAir(XnSimTimeIssue* top, int32_t* nTop, const XnSimTimeIssue& rec)
{
    const int32_t cap = XN_SIM_TIME_TOP_AIR_MAX;
    int32_t n = *nTop;
    if (n >= cap) {
        if (!(rec.magnitude > top[n - 1].magnitude)) {
            return;  // 不比最差的一条更严重 ⇒ 丢弃（同长保留先到者）
        }
        n = cap - 1;  // 挤出最差的一条
    }
    int32_t pos = n;
    while (pos > 0 && rec.magnitude > top[pos - 1].magnitude) {
        top[pos] = top[pos - 1];
        --pos;
    }
    top[pos] = rec;
    *nTop = n + 1;
}

// ── 实际进给反算（**共用内核**）：旧入口与 Ex 入口走**同一条**代码路径 ───────
//
// 为什么共用：两个入口对**合法**入参必须给出**逐位相同**的结果（D-89 ③）。
// 靠"两份实现互相对照"保证逐位一致，是把一致性寄托在人的自觉上；靠**同一条
// 路径**保证，则一致性是**结构性的**——不存在两份代码漂移的可能。
// 口径：`capped` ⟺ **恒线速封顶**把进给压低（倍率不参与该判定，见缺口 ①）。
double sEffectiveFeed(const XnMove* mv, const XnTool* tool, const XnSpindle* spindle,
                      double feedOverride, int32_t* capped)
{
    if (capped != nullptr) {
        *capped = 0;
    }
    if (mv == nullptr || !xn_sim_cut::IsCutKind(mv->kind)) {
        return 0.0;  // 不参与切削
    }
    const double fNom = mv->feed;
    if (fNom <= 0.0) {
        return 0.0;  // 无进给信息
    }
    double feed = fNom;
    if (sEnumRaw(mv->speedMode) == XN_SPEED_SURFACE) {   // **按位取值**（不读枚举值）
        double cap = 0.0;
        if (mv->rpmMax > 0.0) {
            cap = mv->rpmMax;
        }
        if (spindle != nullptr && spindle->rpmMax > 0 &&
            (cap <= 0.0 || static_cast<double>(spindle->rpmMax) < cap)) {
            cap = static_cast<double>(spindle->rpmMax);
        }
        double n = mv->rpm;
        if (cap > 0.0 && n > cap) {
            n = cap;
        }
        if (n > 0.0 && tool != nullptr && tool->dia > 0.0) {
            const double fRpm = kPi * tool->dia * n / 1000.0;  // mm/min
            if (fRpm < feed) {
                feed = fRpm;
                if (capped != nullptr) {
                    *capped = 1;
                }
            }
        }
    }
    if (feedOverride > 0.0) {
        feed *= feedOverride;
    }
    return feed;
}

// ── 受守卫的进给反算（**共用内核**）：旧入口与 `Compute` 走**同一条**路径 ───
//
// 为什么共用：两个调用方对**合法**入参必须给出**逐位相同**的结果（D-89 ③）。
// 靠"两份实现互相对照"保证逐位一致，是把一致性寄托在人的自觉上；靠**同一条
// 路径**保证，则一致性是**结构性的**——不存在两份代码漂移的可能。
//
// `reportToolDia` = 是否发出**刀具侧**诊断：
//   · 旧入口 `XnSimTime_EffectiveFeed` ⇒ `true`（它**没有状态码通道**，诊断是
//     它唯一的报告出口 ⇒ 必须逐次发声）。
//   · `XnSimTime_Compute` ⇒ `false`——刀具侧判据**上提**到**调用级**（W74
//     裁决 ③）：`tool` 是**每次调用一个**的入参 ⇒ 逐 Move 发会把诊断环形
//     缓冲冲掉（真正的告警被挤掉 ⇒ 诊断通道整体失效）。
//   · `XnSimTime_EffectiveFeedEx` **不经过本函数**（它以状态码报告，不重复
//     发诊断——同一件事只在一条通道上出现一次）。
//
// ⚠️ **判据一字不动**：`reportToolDia` 只控制**诊断的发出**，**不**控制**判据**
// ——`tool->dia` 非有限时本内核**照样返回 NaN**（后果不变），只是不再**逐次**
// 发诊断。错误码（D-102 ①）也不动：旧入口 NaN、`…Ex` 报 `XN_BAD_PARAM`。
double sEffectiveFeedGuarded(const XnMove* mv, const XnTool* tool, const XnSpindle* spindle,
                              double feedOverride, int32_t* capped, bool reportToolDia)
{
    // ── 有限性判据置于**任何计算之前**（D-89 ③）────────────────────────────
    //
    // 判据在**进给计算之前**：非有限倍率若进入计算，`feed *= feedOverride`
    // 会把 inf / NaN 灌进中间量 ⇒ 再乘一次、再除一次，错的还是错，但**错得
    // 看不出来源**。放在最前面，NaN 就是"倍率非有限"这一个事实的直接表达。
    //
    // 判据在"参与切削"判据**之前**：倍率是**入参**，它非有限与否与本 Move
    // 是否参与切削无关 ⇒ 非有限时**一律**返回 NaN，不返回"本 Move 不切削 ⇒ 0"。
    // 理由：0 与 NaN 在下游的**可区分性**不同——"不切削所以是 0"是一个可解释
    // 的数，"倍率坏了所以是 0"不是。
    if (!std::isfinite(feedOverride)) {
        if (capped != nullptr) {
            *capped = 0;  // 出参仍被清零（不留调用方的旧值）
        }
        XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                      "XnSimTime_EffectiveFeed: feedOverride 非有限（NaN/±Inf）"
                      " ⇒ 返回 NaN（工时显式失真）；请改用 "
                      "XnSimTime_EffectiveFeedEx 以取得状态码");
        return sNaN();
    }
    /* **第三类浮点入参（D-94）·刀具侧**：本内核读 `tool->dia`（恒线速段的进给
       反算 `f_rpm = π·D·n/1000`）⇒ 非有限时 `tool->dia > 0.0` 恒 false ⇒
       **恒线速封顶判据被静默跳过**（退化为名义进给 ⇒ 该段工时被系统性低估）。
       旧入口**没有错误码通道**（返回 `double`）⇒ 沿 D-89 ③ 的既定口径
       "非有限 ⇒ 返回 NaN"处理：NaN 是唯一能让"不知道"显式传出去的载体
       （不夹 1.0 = 掩盖问题；不夹 0.0 = 机床不动）。
       ⚠️ **判据与错误码一字不动**（D-102 ①）：`reportToolDia` 只控制**诊断的
       发出**，不控制判据 ⇒ 非有限时**照样返回 NaN**。 */
    if (tool != nullptr && !std::isfinite(tool->dia)) {
        if (capped != nullptr) {
            *capped = 0;  // 出参仍被清零（不留调用方的旧值）
        }
        if (reportToolDia) {
            XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                          "XnSimTime_EffectiveFeed: tool->dia 非有限（NaN/±Inf）"
                          " ⇒ 返回 NaN（恒线速封顶判据失效，工时显式失真）；请改用 "
                          "XnSimTime_EffectiveFeedEx 以取得状态码");
        }
        return sNaN();
    }
    /* **第三类浮点入参（D-94）·Move 载荷侧**（W70）：`mv->feed` / `mv->rpm` /
       `mv->rpmMax` 是**刀路 IR 的载荷**（本层只读、不拥有）⇒ 浮点藏在签名
       之外 ⇒ 非有限时的后果与 `tool->dia` **同一类**：
         · `mv->feed = +Inf` ⇒ 旧行为返回 `inf` ⇒ `段长/inf = 0` ⇒ **工时被
           静默算成 0**（D-89 ③ 要消灭的那个错数）；`NaN` ⇒ `fNom <= 0.0` 恒假
           ⇒ 进给为 NaN ⇒ 下游 `feed > kTimeEps` 恒假 ⇒ 该段**不参与切削**；
         · `mv->rpm` / `mv->rpmMax` 非有限 ⇒ 恒线速封顶判据被**静默跳过**
           （`n > cap` / `cap > 0.0` 恒假）⇒ 实际进给退化为名义进给 ⇒ 该段
           工时被**系统性低估**。
       旧入口**没有错误码通道**（返回 `double`）⇒ 沿 D-89 ③ 的既定口径
       "非有限 ⇒ 返回 NaN"处理：NaN 是唯一能让"不知道"显式传出去的载体
       （不夹 1.0 = 掩盖问题；不夹 0.0 = 机床不动）。
       ⚠️ 判据**追加在既有守卫之后**（D-102 ①：既有守卫的判据与错误码不动）
       ⇒ 同一 Move 若同时带坏倍率与坏载荷，报出来的仍是**倍率**那条诊断。
       ⚠️ **Move 载荷侧是逐 Move 的事实**（与刀具侧不同）⇒ 诊断**逐 Move 发**
       是对的，不上提。 */
    if (mv != nullptr) {
        if (!std::isfinite(mv->feed)) {
            if (capped != nullptr) {
                *capped = 0;  // 出参仍被清零（不留调用方的旧值）
            }
            XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                          "XnSimTime_EffectiveFeed: mv->feed 非有限（NaN/±Inf）"
                          " ⇒ 返回 NaN（工时显式失真）；请改用 "
                          "XnSimTime_EffectiveFeedEx 以取得状态码");
            return sNaN();
        }
        if (!std::isfinite(mv->rpm)) {
            if (capped != nullptr) {
                *capped = 0;  // 出参仍被清零（不留调用方的旧值）
            }
            XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                          "XnSimTime_EffectiveFeed: mv->rpm 非有限（NaN/±Inf）"
                          " ⇒ 返回 NaN（恒线速封顶判据失效，工时显式失真）；"
                          "请改用 XnSimTime_EffectiveFeedEx 以取得状态码");
            return sNaN();
        }
        if (!std::isfinite(mv->rpmMax)) {
            if (capped != nullptr) {
                *capped = 0;  // 出参仍被清零（不留调用方的旧值）
            }
            XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                          "XnSimTime_EffectiveFeed: mv->rpmMax 非有限（NaN/±Inf）"
                          " ⇒ 返回 NaN（恒线速封顶判据失效，工时显式失真）；"
                          "请改用 XnSimTime_EffectiveFeedEx 以取得状态码");
            return sNaN();
        }
    }
    return sEffectiveFeed(mv, tool, spindle, feedOverride, capped);
}

// ── 工时归一后的上下文（**整条**与**逐工位**两种模式共用 ⇒ 零口径分叉）────
//
// **一份归一、两种归集**是本波的核心纪律：两种模式的工时**逐段同源**
// （硬要求：**同一段 Move 的工时贡献必须逐位相等**，不是"两套近似"）。
//
// ⚠️ 机床 / 刀具**按值**存放（不是指针）：归一函数返回后调用方的栈帧就没了
// ⇒ 存指针会留下**悬垂指针**（`XnMachine_Ask` / `XnTool_Ask` 的载荷必须活到
// 核算结束）。
struct XnTimeCtx {
    XnSimTimeOpts o;       ///< 归一后的选项（可空 ⇒ 缺省）
    XnMachine    mach;     ///< 机床载荷（`hasMach` 为 0 时内容无意义）
    XnTool       tool;     ///< 刀具载荷（`hasTool` 为 0 时内容无意义）
    bool   hasMach;        ///< 非 0 = `mach` 有效
    bool   hasTool;        ///< 非 0 = `tool` 有效
    double feedOverride;   ///< 归一后的进给倍率（有限性判据在归一**之后**）
    double rapidRate;      ///< 归一后的快移速率（mm/min；已乘快移倍率）
    double settleSec;      ///< 定位稳定时间（s；取自机床 `settleTimeMs`）
    bool   feedUnknown;    ///< 进给倍率非有限 ⇒ 切削工时未知（NaN）
    bool   rapidUnknown;   ///< 快移倍率 / 速率非有限 ⇒ 快移工时未知（NaN）
    bool   toolChgUnknown; ///< 换刀时间非有限 ⇒ 换刀工时未知（NaN）
    bool   orientUnknown;  ///< 定向时间非有限 ⇒ 定向工时未知（NaN）
    bool   orientable;     ///< 机床可定向（定向次数 = 换刀次数）
};

// ── 工时累加器（**整条**与**逐工位**共用同一份 ⇒ 零口径分叉）─────────────
//
// 字段与 `XnSimTimeBreakdown` 的同名项**一一对应**（整条模式下它就是那份
// 分解的内部形态）⇒ 两种模式的**算术表达式逐字相同**。
struct XnTimeAccum {
    int32_t nMoves;             ///< 归属本累加器的 Move 数
    int32_t nCutMoves;          ///< 参与切削的 Move 数
    int32_t nRapidMoves;        ///< 快移 Move 数
    int32_t nDrillMoves;        ///< 钻孔 Move 数
    int32_t nToolChanges;       ///< 换刀次数
    int32_t nSettleEvents;      ///< 定位稳定事件数
    int32_t nAirCutMoves;       ///< 空切 Move 数
    int32_t nSpeedCapped;       ///< 因恒线速封顶而降速的 Move 数
    double  cutLength;          ///< 切削长度（mm）
    double  rapidLength;        ///< 快移长度（mm）
    double  cutTimeSec;         ///< 切削工时（s）
    double  airCutTimeSec;      ///< 空切工时（s）
    double  materialCutTimeSec; ///< 切削到料的工时（s）
    double  rapidTimeSec;       ///< 快移工时（s）
    double  minActualFeed;      ///< 最小实际进给（mm/min）
    bool    hasFeedSample;      ///< 是否采到过有效进给样本
    bool    feedSampleUnknown;  ///< 出现过非有限有效进给 ⇒ 进给统计量未知
    double  feedWeighted;       ///< Σ(长度 × 实际进给)
    double  feedLength;         ///< Σ(长度)
};

// ── 由累加器导出的各段工时（**整条**与**逐工位**同款公式）────────────────
struct XnTimeTotals {
    double cutTimeSec;         ///< 切削工时（s）
    double airCutTimeSec;      ///< 空切工时（s）
    double materialCutTimeSec; ///< 切削到料的工时（s）
    double rapidTimeSec;       ///< 快移工时（s）
    double toolChangeTimeSec;  ///< 换刀工时（s）
    double orientTimeSec;      ///< 定向工时（s）
    double settleTimeSec;      ///< 定位稳定工时（s）
    double totalTimeSec;       ///< 总工时（s）
    double minActualFeed;      ///< 最小实际进给（mm/min）
    double avgActualFeed;      ///< 平均实际进给（mm/min；按长度加权）
};

// ── 发一条"全局浮点入参非有限"的诊断（**每次调用一条**）──────────────────
//
// 倍率 / 速率 / 换刀时间 / 定向时间是**全局入参** ⇒ 逐 Move 发会把诊断环形
// 缓冲（`XN_DIAG_MAX_RECORDS`）冲掉 ⇒ 真正的告警被挤掉（W70 的口径）。
// **入口名由调用方给出** ⇒ 同一份判据在**整条**与**逐工位**两个入口各报自己
// 的名字（调用方能一眼看出是哪条路径算出来的）。
//
// @param fnName 入口名（如 `XnSimTime_Compute`）
// @param tail   消息正文（**不含**入口名与冒号）
void sDiagNonFinite(const char* fnName, const char* tail)
{
    char msg[1024];
    const int n = snprintf(msg, sizeof(msg), "%s: %s", fnName, tail);
    if (n < 0 || static_cast<int64_t>(n) >= static_cast<int64_t>(sizeof(msg))) {
        return;   // 装不下 ⇒ **不发**（半截消息比没有消息更坏）
    }
    XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM, msg);
}

// ── 选项归一 + 实体读取 + 有限性判据（**整条**与**逐工位**共用）───────────
//
// **一份归一、两种归集** ⇒ 两种模式的工时**逐段同源**（硬要求）。
//
// @param part    分区号（用于校验 `opts` 内句柄的分区归属）
// @param opts    选项（可空 = 全部默认）
// @param fnName  诊断消息里的入口名
// @param ctx     接收归一后的上下文
// @return `XN_OK`；`structSize` 不符 ⇒ `XN_BAD_PARAM`；句柄跨区 ⇒
//         `XN_WRONG_PARTITION`；句柄悬空 ⇒ 如实上报
XnStatus sPrepareTime(int32_t part, const XnSimTimeOpts* opts, const char* fnName,
                       XnTimeCtx* ctx)
{
    if (ctx == nullptr) {
        return XN_BAD_PARAM;
    }
    // ── 选项归一（可空 = 全部默认）─────────────────────────────────────────
    XnSimTimeOpts o = {};
    if (opts != nullptr) {
        if (opts->structSize != static_cast<int32_t>(sizeof(XnSimTimeOpts))) {
            return XN_BAD_PARAM;
        }
        o = *opts;
    } else {
        o.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
        o.settleOnRapid = 1;        // 默认：快移后计一次定位稳定
        o.settleOnLead = 1;         // 默认：进退刀后计一次定位稳定
        o.settleOnToolChange = 0;   // 默认：换刀后不计
        o.countDrillAsCut = 1;      // 默认：钻孔段计入切削时间
        o.pad0 = 0;
        o.toolChangeSec = 0.0;
        o.orientSec = 0.0;
        o.rapidRateMmPerMin = 0.0;
        o.feedOverride = 0.0;
        o.rapidOverride = 0.0;
        o.mach = XN_HANDLE_NULL;
        o.tool = XN_HANDLE_NULL;
        o.airCut = nullptr;
        o.airCutCtx = nullptr;
    }
    if (o.mach != XN_HANDLE_NULL && XN_HANDLE_PARTITION(o.mach) != part) {
        return XN_WRONG_PARTITION;
    }
    if (o.tool != XN_HANDLE_NULL && XN_HANDLE_PARTITION(o.tool) != part) {
        return XN_WRONG_PARTITION;
    }

    // ── 实体读取（机床 / 刀具）：句柄悬空如实上报 ─────────────────────────
    ctx->o = o;
    ctx->hasMach = false;
    ctx->hasTool = false;
    const XnMachine* machPtr = nullptr;
    if (o.mach != XN_HANDLE_NULL) {
        const XnStatus st = XnMachine_Ask(o.mach, &ctx->mach);
        if (st != XN_OK) {
            return st;
        }
        ctx->hasMach = true;
        machPtr = &ctx->mach;
    }
    const XnTool* toolPtr = nullptr;
    if (o.tool != XN_HANDLE_NULL) {
        const XnStatus st = XnTool_Ask(o.tool, &ctx->tool);
        if (st != XN_OK) {
            return st;
        }
        ctx->hasTool = true;
        toolPtr = &ctx->tool;
    }

    // ── 倍率与速率归一（口径歧义见本文件头缺口 ②）─────────────────────────
    double feedOverride = o.feedOverride;
    if (feedOverride <= 0.0 && machPtr != nullptr && machPtr->feedOverride > 0.0) {
        feedOverride = machPtr->feedOverride;
    }
    if (feedOverride <= 0.0) {
        feedOverride = 1.0;
    }
    // ── 倍率有限性判据（D-89 ③）：非有限 ⇒ 切削工时**未知** ⇒ 显式传播 NaN ──
    //
    // 判据放在**归一之后**：归一会采纳机床的 `feedOverride`（缺口 ②），那也是
    // 一个倍率 ⇒ 同样要判。只发**一条**诊断：倍率是**全局**入参，逐 Move 发
    // 会把诊断环形缓冲（`XN_DIAG_MAX_RECORDS`）冲掉，真正的告警反被挤掉。
    const bool feedUnknown = !std::isfinite(feedOverride);
    if (feedUnknown) {
        sDiagNonFinite(fnName, "feedOverride 非有限（NaN/±Inf）⇒ 切削段"
                               "工时未知（总工时显式失真为 NaN，不可用于报价）");
    }
    double rapidOverride = o.rapidOverride;
    if (rapidOverride <= 0.0 && machPtr != nullptr && machPtr->rapidOverride > 0.0) {
        rapidOverride = machPtr->rapidOverride;
    }
    if (rapidOverride <= 0.0) {
        rapidOverride = 1.0;
    }
    double rapidRate = o.rapidRateMmPerMin;
    if (rapidRate <= 0.0) {
        rapidRate = sRapidRate(machPtr);
    }
    /* ── **W70：其余三项全局浮点入参的有限性判据**（口径与上面同源）─────────
       判据放在**归一之后**：归一会采纳机床的 `rapidOverride` 与
       `limit.rapidMax`（那些也是倍率 / 速率）⇒ 同样要判。逐项**各发一条
       诊断**：倍率 / 速率是**全局**入参，逐 Move 发会把诊断环形缓冲
       （`XN_DIAG_MAX_RECORDS`）冲掉，真正的告警反被挤掉。
         · `rapidOverride` 非有限 ⇒ 快移倍率未知 ⇒ **快移工时未知** ⇒ 显式
           NaN（`+Inf` 时 `len/inf = 0` ⇒ **快移工时被静默算成 0**；`NaN` 时
           `rapidRate > kTimeEps` 恒假 ⇒ 整段快移工时**静默漏算**）；
         · `rapidRateMmPerMin` 非有限 ⇒ 快移速率未知 ⇒ 同上；
         · `toolChangeSec` / `orientSec` 非有限 ⇒ 换刀 / 定向工时未知 ⇒ 显式
           NaN（`+Inf` 时该段工时为 `+Inf` ⇒ **总工时为无穷大**；`NaN` 时该段
           被 IEEE 运算**静默染成** NaN ⇒ 调用方**分辨不出是哪一项坏了**）。
       ⚠️ **不夹 0、不夹 1.0**（D-89 ③ 已明文否决）：`0` 是"静默低估"，
          `1.0` 是"掩盖问题"。本入口**不因非有限而报错**（报错会把仍可算的段
          一并丢掉）⇒ 以 NaN 传播 + 一条诊断报告。 */
    const bool rapidOverrideUnknown = !std::isfinite(rapidOverride);
    if (rapidOverrideUnknown) {
        sDiagNonFinite(fnName, "rapidOverride 非有限（NaN/±Inf）⇒ 快移"
                               "倍率未知（快移工时显式失真为 NaN，总工时不可用于报价）");
    }
    const bool rapidRateUnknown = !std::isfinite(rapidRate);
    if (rapidRateUnknown) {
        sDiagNonFinite(fnName, "rapidRateMmPerMin 非有限（NaN/±Inf）⇒ "
                               "快移速率未知（快移工时显式失真为 NaN，总工时不可用于报价）");
    }
    const bool toolChgUnknown = !std::isfinite(o.toolChangeSec);
    if (toolChgUnknown) {
        sDiagNonFinite(fnName, "toolChangeSec 非有限（NaN/±Inf）⇒ 换刀"
                               "工时未知（总工时显式失真为 NaN，不可用于报价）");
    }
    const bool orientUnknown = !std::isfinite(o.orientSec);
    if (orientUnknown) {
        sDiagNonFinite(fnName, "orientSec 非有限（NaN/±Inf）⇒ 定向"
                               "工时未知（总工时显式失真为 NaN，不可用于报价）");
    }
    /* ── **刀具侧**非有限判据：诊断**在调用级发一条**（W74 裁决 ③）────────────
       `tool` 是**每次调用一个**的入参（`opts->tool` 句柄 ⇒ `XnTool_Ask` 取一次），
       **不是逐 Move 的** ⇒ 诊断**每次调用一条**，**不是逐 Move 一条**。
       理由：一条刀路上百万条 Move ⇒ 逐 Move 发会把诊断环形缓冲
       （`XN_DIAG_MAX_RECORDS`）**冲掉** ⇒ 真正的告警被挤掉 ⇒ **诊断通道整体
       失效**（比多发几条诊断坏得多）。口径与 W70 对全局入参定的「**全局入参
       ⇒ 一条诊断**」**一致**（倍率 / 速率 / 时间是全局入参，刀具也是）。
       ⚠️ **判据与错误码一字不动**（D-102 ①）：非有限 ⇒ **同一后果**（逐 Move 的
       实际进给仍为 NaN ⇒ 该段工时仍显式失真为 NaN）；改的只是**诊断的发出
       频率**。本层只读 `tool->dia`（`XnTool` 的其余 13 个 `double` 本层
       **不读** ⇒ 不拒，不误拒）。 */
    if (toolPtr != nullptr && !std::isfinite(toolPtr->dia)) {
        sDiagNonFinite(fnName, "tool->dia 非有限（NaN/±Inf）⇒ 恒线速封顶"
                               "判据失效（工时显式失真为 NaN，总工时不可用于报价）；"
                               "**每次调用一条**诊断（刀具侧是每次调用一个的入参）");
    }
    const bool rapidUnknown = rapidOverrideUnknown || rapidRateUnknown;
    if (rapidRate > 0.0) {
        rapidRate *= rapidOverride;
    }
    double settleSec = 0.0;
    if (machPtr != nullptr && machPtr->settleTimeMs > 0) {
        settleSec = static_cast<double>(machPtr->settleTimeMs) / 1000.0;
    }

    ctx->feedOverride = feedOverride;
    ctx->rapidRate = rapidRate;
    ctx->settleSec = settleSec;
    ctx->feedUnknown = feedUnknown;
    ctx->rapidUnknown = rapidUnknown;
    ctx->toolChgUnknown = toolChgUnknown;
    ctx->orientUnknown = orientUnknown;
    ctx->orientable = (machPtr != nullptr) && (machPtr->spindle.orientable != 0);
    return XN_OK;
}

// ── 逐 Move 推进（**一次遍历整条刀路**；遍历按序号升序 ⇒ 与并行度无关，P6）──
//
// **两种归集模式共用这一段代码**（硬要求：**同一段 Move 的工时贡献逐位相等**
// ——不是"两套近似"）：
//   · `perStation == false` ⇒ 全部记进 `accs[0]`（**整条**口径）；
//   · `perStation == true`  ⇒ 按**工位归属**记进 `accs[owner]`（**逐工位**口径）。
//
// **工位归属**：`XN_LINK_STATION` 标记**按索引升序**出现 ⇒ 第 j 个标记**开启**
// 第 j 个工位（0 起）⇒ **标记本身属该工位**；**第一个标记之前**的那段刀位归
// **第 0 工位**（与门面 `XnSim_RunStations` **同一份判据**：
// `src/Sim/StationIndex.h` ⇒ 两处**不可能**分叉）。
//
// @param tp         刀路（只读）
// @param ctx        归一后的上下文
// @param accs       累加器数组
// @param nAccs      累加器个数（整条 = 1；逐工位 = 工位数）
// @param perStation 非 0 = 逐工位归集
// @param topAir     最严重空切的定位记录（**可空** = 不记；仅整条模式用）
// @param nTopAir    记录条数（就地回填；`topAir` 非空时**必须**非空）
// @return `XN_OK`；Move 取不到 ⇒ 如实上报；工位归属越界 ⇒ `XN_BAD_PARAM`
//         （**不可达**：工位数 = max(标记数, 1) ⇒ owner <= 标记数 − 1 < 工位数）
XnStatus sAccumulateTime(const XnToolpath* tp, const XnTimeCtx& ctx,
                         XnTimeAccum* accs, int32_t nAccs, bool perStation,
                         XnSimTimeIssue* topAir, int32_t* nTopAir)
{
    if (tp == nullptr || accs == nullptr || nAccs <= 0) {
        return XN_BAD_PARAM;
    }
    const int32_t nMoves = XnToolpath_Count(tp);
    const XnMachine* machPtr = ctx.hasMach ? &ctx.mach : nullptr;
    const XnTool* toolPtr = ctx.hasTool ? &ctx.tool : nullptr;
    const XnSpindle* spindlePtr = (machPtr != nullptr) ? &machPtr->spindle : nullptr;
    const XnMove* prev = nullptr;
    int32_t prevTool = 0;
    int32_t cur = -1;   // 当前工位号（−1 = 还在第一个标记之前）

    for (int32_t i = 0; i < nMoves; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus stMv = XnToolpath_At(tp, i, &mv);
        if (stMv != XN_OK || mv == nullptr) {
            return (stMv != XN_OK) ? stMv : XN_BAD_PARAM;
        }
        const double len = xn_sim_segment::SegmentLength(prev, mv);
        const bool drill = (sEnumRaw(mv->kind) == XN_MOVE_DRILL);   // **按位取值**
        const bool cutMove = drill ? (ctx.o.countDrillAsCut != 0) : xn_sim_cut::IsCutKind(mv->kind);

        // ── 工位归属（**逐工位**模式的归集目标；与门面**同一份判据**）──────
        if (xn_sim_station::IsStationMark(mv)) {
            ++cur;      // 标记**开启**下一个工位（0 起；标记**本身**属该工位）
        }
        const int32_t owner = xn_sim_station::OwnerOf(cur);
        if (perStation && owner >= nAccs) {
            // **不可达**（工位数 = max(标记数, 1) ⇒ owner <= 标记数 − 1 < 工位数）；
            // 一旦触发说明工位计数与遍历**分叉**了 ⇒ 如实报错（**不静默归工位 0**）。
            return XN_BAD_PARAM;
        }
        XnTimeAccum& a = accs[perStation ? owner : 0];
        a.nMoves += 1;

        // ── Move 分类计数 ──────────────────────────────────────────────────
        if (sEnumRaw(mv->kind) == XN_MOVE_RAPID) {   // **按位取值**（不读枚举值）
            a.nRapidMoves += 1;
            a.rapidLength += len;
        } else if (drill) {
            a.nDrillMoves += 1;
            if (cutMove) {
                a.nCutMoves += 1;
                a.cutLength += len;
            }
        } else if (cutMove) {
            a.nCutMoves += 1;
            a.cutLength += len;
        }

        // ── 切削工时（含空切分列）──────────────────────────────────────────
        if (cutMove) {
            int32_t capped = 0;
            // 刀具侧诊断**已在调用级发那一条**（W74 裁决 ③）⇒ 逐 Move 调用
            // **关闭**刀具侧诊断（`reportToolDia = false`），避免把诊断环形
            // 缓冲冲掉。**判据与后果一字不动**：非有限刀径仍使本 Move 的实际
            // 进给为 NaN ⇒ 该段工时仍显式失真。
            const double feed = ctx.feedUnknown
                ? sNaN()
                : sEffectiveFeedGuarded(mv, toolPtr, spindlePtr, ctx.feedOverride, &capped,
                                        false);
            if (capped != 0) {
                a.nSpeedCapped += 1;
            }
            if (!std::isfinite(feed)) {
                // ── 有效进给**非有限** ⇒ 该段工时**未知** ⇒ 显式传播 NaN ─────
                // 不得夹 0：`len/inf = 0` 正是 D-89 ③ 要消灭的那个错数（工时
                // 被静默算成 0 ⇒ 进报价与排程 ⇒ 到车间才结算）。也不得夹 1.0
                // 或换缺省：那会**掩盖**"倍率坏了"这个事实（D-89 ③ 明文否决）。
                // 段长为 0 的 Move 不贡献工时 ⇒ 不传播（无时间可算）。
                a.feedSampleUnknown = true;
                if (len > kLenEps) {
                    const double segTime = sNaN();
                    a.cutTimeSec += segTime;
                    const bool air = (ctx.o.airCut != nullptr) &&
                                     (ctx.o.airCut(ctx.o.airCutCtx, i) != 0);
                    if (air) {
                        a.airCutTimeSec += segTime;
                        a.nAirCutMoves += 1;
                    } else {
                        a.materialCutTimeSec += segTime;
                    }
                }
            } else if (feed > kTimeEps) {
                if (!a.hasFeedSample || feed < a.minActualFeed) {
                    a.minActualFeed = feed;
                }
                a.hasFeedSample = true;
                a.feedWeighted += len * feed;
                a.feedLength += len;
                if (len > kLenEps) {
                    const double segTime = len / feed * kMinToSec;  // mm/(mm/min) → s
                    a.cutTimeSec += segTime;
                    const bool air = (ctx.o.airCut != nullptr) &&
                                     (ctx.o.airCut(ctx.o.airCutCtx, i) != 0);
                    if (air) {
                        a.airCutTimeSec += segTime;
                        a.nAirCutMoves += 1;
                        if (topAir != nullptr) {
                            XnSimTimeIssue rec = {};
                            rec.structSize = static_cast<int32_t>(sizeof(XnSimTimeIssue));
                            rec.seg = XN_TIMESEG_AIRCUT;
                            rec.moveIndex = i;
                            rec.pad0 = 0;
                            rec.pt = mv->pt;
                            rec.magnitude = len;  // 该段长度（mm）
                            sInsertTopAir(topAir, nTopAir, rec);
                        }
                    } else {
                        a.materialCutTimeSec += segTime;
                    }
                }
            }
        } else if (sEnumRaw(mv->kind) == XN_MOVE_RAPID) {   // **按位取值**（不读枚举值）
            if (len > kLenEps) {
                if (ctx.rapidUnknown) {
                    // ── 快移倍率 / 速率**未知** ⇒ 该段快移工时**未知** ⇒ 显式
                    // NaN（**不得**夹 0：`len/inf = 0` 正是 D-89 ③ 要消灭的
                    // 那个错数——一个"看起来合理"的 0 会进报价与排程）。
                    a.rapidTimeSec += sNaN();
                } else if (ctx.rapidRate > kTimeEps) {
                    a.rapidTimeSec += len / ctx.rapidRate * kMinToSec;
                }
            }
        }

        // ── 换刀事件（刀号变化即换刀；刀号 0 = 不换刀）────────────────────
        bool toolChanged = false;
        if (mv->tool != 0 && mv->tool != prevTool) {
            a.nToolChanges += 1;
            toolChanged = true;
        }
        if (mv->tool != 0) {
            prevTool = mv->tool;
        }

        // ── 定位稳定事件（快移后 / 进退刀后 / 换刀后，各由开关控制）────────
        if (ctx.o.settleOnRapid != 0 && sEnumRaw(mv->kind) == XN_MOVE_RAPID) {   // **按位取值**
            a.nSettleEvents += 1;
        }
        if (ctx.o.settleOnLead != 0 &&
            (sEnumRaw(mv->kind) == XN_MOVE_LEAD_IN ||    // **按位取值**（不读枚举值）
             sEnumRaw(mv->kind) == XN_MOVE_LEAD_OUT)) {
            a.nSettleEvents += 1;
        }
        if (ctx.o.settleOnToolChange != 0 && toolChanged) {
            a.nSettleEvents += 1;
        }

        prev = mv;
    }
    return XN_OK;
}

// ── 由累加器导出各段工时（**整条**与**逐工位**同款公式）──────────────────
//
// ⚠️ **算术表达式与顺序一字不动**（与本文件原 `XnSimTime_Compute` 的尾部
// 逐字相同）⇒ 整条模式的结果**逐位不变**（零回归）。
//
// @param ctx 归一后的上下文
// @param a   累加器（整条 = 全刀路；逐工位 = 该工位的那一份）
// @return 各段工时
XnTimeTotals sDeriveTotals(const XnTimeCtx& ctx, const XnTimeAccum& a)
{
    XnTimeTotals t = {};
    t.cutTimeSec = a.cutTimeSec;
    t.airCutTimeSec = a.airCutTimeSec;
    t.materialCutTimeSec = a.materialCutTimeSec;
    t.rapidTimeSec = a.rapidTimeSec;
    // ── 换刀 / 定向 / 定位稳定三段 ────────────────────────────────────────
    // 非有限的 `toolChangeSec` / `orientSec` ⇒ 该段工时**未知** ⇒ 显式 NaN
    // （不夹 0、不夹 1.0；理由见上面的判据块）。
    // ⚠️ 计数为 0 时该段本无贡献，本实现**仍给 NaN** ⇒ 换来一条**可判别的
    //    不变式**：「**任一**非有限的全局入参 ⇒ 总工时恒为 NaN」⇒ 调用方
    //    一眼可辨"这份工时不可用"，不必逐项追问是哪一项坏了。
    t.toolChangeTimeSec = ctx.toolChgUnknown
        ? sNaN()
        : ctx.o.toolChangeSec * static_cast<double>(a.nToolChanges);
    const int32_t nOrientEvents = ctx.orientable ? a.nToolChanges : 0;
    t.orientTimeSec = ctx.orientUnknown
        ? sNaN()
        : ctx.o.orientSec * static_cast<double>(nOrientEvents);
    t.settleTimeSec = ctx.settleSec * static_cast<double>(a.nSettleEvents);
    t.totalTimeSec = t.cutTimeSec + t.toolChangeTimeSec + t.orientTimeSec +
                      t.rapidTimeSec + t.settleTimeSec;
    /* 进给统计量（`minActualFeed` / `avgActualFeed`）：**出现过非有限有效进给**
       ⇒ 统计量**未知** ⇒ 显式 NaN（**不**夹 0 / 不夹 1.0）⇒ 与 `cutTimeSec`
       的 NaN 传播**同款**（一个坏进给 ⇒ 整份进给统计**都不可信**）。 */
    t.minActualFeed = a.feedSampleUnknown ? sNaN()
                                          : (a.hasFeedSample ? a.minActualFeed : 0.0);
    t.avgActualFeed = a.feedSampleUnknown
        ? sNaN()
        : ((a.feedLength > kLenEps) ? (a.feedWeighted / a.feedLength) : 0.0);
    return t;
}

// ── 数工位标记（**只扫不写**；遍历按序号升序 ⇒ 与遍历顺序无关，P6）────────
//
// @param tp    刀路（只读）
// @param nMark 接收工位标记数（`XN_LINK_STATION` 的出现次数）
// @return `XN_OK`；Move 取不到 ⇒ 如实上报
XnStatus sCountStationMarks(const XnToolpath* tp, int32_t* nMark)
{
    if (tp == nullptr || nMark == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(tp);
    int32_t count = 0;   // 标记数（**只读不写**：失败路径不改写调用方出参）
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus st = XnToolpath_At(tp, i, &mv);
        if (st != XN_OK || mv == nullptr) {
            return (st != XN_OK) ? st : XN_BAD_PARAM;
        }
        if (xn_sim_station::IsStationMark(mv)) {
            ++count;
        }
    }
    *nMark = count;
    return XN_OK;
}

}  // namespace

/**
 * @brief 反算一条 Move 的**实际进给**（恒线速封顶后的真实值）。[STABLE]
 * @param[in]  mv           Move（只读）。
 * @param[in]  tool         刀具（可空 = 无刀具信息，按名义进给处理）。
 * @param[in]  spindle      主轴参数（可空 = 无封顶约束）。
 * @param[in]  feedOverride 进给倍率（0 = 不额外缩放）。
 * @param[out] capped       接收"是否因封顶而降速"标志（可空）。
 * @return 实际进给（mm/min）；该 Move 不参与切削时返回 0。
 * @note **恒线速段必须按实际转速反算**（10 篇 §6）：
 *
 *        ```
 *        f_nom = mv->feed
 *        若 speedMode == XN_SPEED_SURFACE:
 *            cap  = min(mv->rpmMax, spindle->rpmMax)   （仅取 > 0 者）
 *            n    = min(mv->rpm, cap)
 *            f_rpm = π * D * n / 1000      （D = 刀具直径 mm，n = rpm）
 *            f     = min(f_nom, f_rpm)
 *        否则:
 *            f = f_nom
 *        f *= feedOverride
 *        ```
 *
 *        `capped` 置位 ⟺ **恒线速封顶把进给压低**（即 `f_rpm < f_nom`）。
 *        **进给倍率不参与该判定**——倍率缩小与"封顶"是两件事，混在一起会让
 *        `nSpeedCapped` 谎报"因主轴封顶降速"（口径说明见本文件头缺口 ①）。
 * @note `mv->rpm <= 0` 时无转速信息可反算，退化为名义进给且 `capped` 不置位；
 *       无刀具（`tool == nullptr`）时无刀径可反算，同样退化为名义进给。
 * @note 参与切削的 Move 口径：FEED / ARC / HELIX / TROCHOID / LEAD_IN /
 *       LEAD_OUT / DRILL；RAPID / DWELL / ARC_MORPH 返回 0。
 * @note **进给倍率必须有限**（D-89 ③）：`feedOverride` 为 NaN / ±Inf 时本入口
 *       **返回 NaN**（并发一条诊断），**不**夹成 1.0、**不**夹成 0.0——夹 1.0
 *       是**掩盖**问题，夹 0.0 是"零进给 = 机床不动"，风险不低于 NaN，两者均
 *       已被 D-89 ③ 明文否决。判据在**任何计算之前**、且在"是否参与切削"
 *       判据**之前**（倍率是入参，它坏不坏与本 Move 是否切削无关）。
 * @note 本入口**没有错误码通道**（返回类型是 `double`）⇒ 需要状态码的调用方
 *       请用 `XnSimTime_EffectiveFeedEx`（只追加，不破 ABI）。
 * @note **本入口逐次发刀具侧诊断**（`tool->dia` 非有限 ⇒ 一条）：它没有状态码
 *       通道，诊断是它唯一的报告出口。`XnSimTime_Compute` 则把**刀具侧**判据
 *       **上提到调用级**（**每次调用一条**）——`tool` 是每次调用一个的入参，
 *       逐 Move 发会把诊断环形缓冲冲掉（W74 裁决 ③）。两处的**判据与后果
 *       完全相同**（非有限 ⇒ 实际进给 NaN）。
 */
double XnSimTime_EffectiveFeed(const XnMove* mv, const XnTool* tool,
                               const XnSpindle* spindle, double feedOverride,
                               int32_t* capped)
{
    // 与 `Compute` **共用同一条**受守卫内核（`sEffectiveFeedGuarded`）⇒ 对**合法**
    // 入参两者的返回值**逐位相同**是**结构性**的，不是"两份实现互相对照"。
    // 本入口传 `reportToolDia = true`：它**没有状态码通道**，诊断是它唯一的
    // 报告出口 ⇒ **逐次发声**（`Compute` 在调用级发那一条，见 W74 裁决 ③）。
    return sEffectiveFeedGuarded(mv, tool, spindle, feedOverride, capped, true);
}

/**
 * @brief 反算一条 Move 的**实际进给**——**可报错**版本（`XnStatus` 通道）。[STABLE]
 * @param[in]  mv           Move（只读）。
 * @param[in]  tool         刀具（可空 = 无刀具信息，按名义进给处理）。
 * @param[in]  spindle      主轴参数（可空 = 无封顶约束）。
 * @param[in]  feedOverride 进给倍率（0 = 不额外缩放；**必须有限**）。
 * @param[out] capped       接收"是否因封顶而降速"标志（可空）。
 * @param[out] out          接收实际进给（mm/min；该 Move 不参与切削时为 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为空，或 `feedOverride` 非有限。
 * @note **与 `XnSimTime_EffectiveFeed` 同源**：两者走**同一条**计算路径 ⇒ 对
 *        **合法**入参，`*out` 与旧入口的返回值**逐位相同**（不是"约定相同"，
 *        是**同一条代码**的两次执行）。
 * @note **失败不改写调用方出参**：`out` 为空或倍率非有限时，`*out` 与
 *        `*capped` **一个字节都不动** ⇒ 调用方可区分"算出来的 0"与"没算出来"。
 * @note **本入口不重复发诊断**：状态码**就是**报告（旧入口无状态码通道，
 *        才必须靠诊断发声）⇒ 同一件事只在一条通道上出现一次。
 * @note 旧入口的语义**不变**：本入口是**只追加**的补充（不破 ABI，见 D-38），
 *        旧入口的返回值口径、倍率语义（`<= 0` = 不覆盖）一字未改。
 */
XnStatus XnSimTime_EffectiveFeedEx(const XnMove* mv, const XnTool* tool,
                                   const XnSpindle* spindle, double feedOverride,
                                   int32_t* capped, double* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;  // 无处交付 ⇒ 失败；不改写任何出参
    }
    if (!std::isfinite(feedOverride)) {
        return XN_BAD_PARAM;  // 失败路径不改写调用方出参（out 与 capped 均不动）
    }
    /* **第三类浮点入参（D-94）·刀具侧**：本入口读 `tool->dia`（恒线速段的进给
       反算 `f_rpm = π·D·n/1000`）⇒ 非有限一律 `XN_BAD_PARAM`（不夹值、不换
       缺省、不静默忽略）。危害：非有限刀径使 `tool->dia > 0.0` 恒 false ⇒
       **恒线速封顶判据被静默跳过** ⇒ 实际进给退化为名义进给 ⇒ 该段工时被
       系统性低估。校验置于**任何落笔之前** ⇒ 失败时 `*out` 与 `*capped`
       **逐字节未改写**。 */
    if (tool != nullptr && !std::isfinite(tool->dia)) {
        return XN_BAD_PARAM;
    }
    /* **第三类浮点入参（D-94）·Move 载荷侧**（W70）：`mv->feed` / `mv->rpm` /
       `mv->rpmMax` 非有限一律 `XN_BAD_PARAM`（不夹值、不换缺省、不静默忽略）。
       危害：非有限进给使 `fNom <= 0.0` 恒假 ⇒ 进给为 inf / NaN ⇒ `段长/inf = 0`
       ⇒ **工时被静默算成 0**；非有限转速使恒线速封顶判据被**静默跳过** ⇒
       实际进给退化为名义进给 ⇒ 该段工时被**系统性低估**。校验置于**任何落笔
       之前** ⇒ 失败时 `*out` 与 `*capped` **逐字节未改写**。
       ⚠️ `mv == nullptr` **不拒**（旧入口对它的语义是"无 Move ⇒ 无进给 ⇒ 0"，
       本入口**平移**该语义，见下方 @note）。 */
    if (mv != nullptr) {
        if (!std::isfinite(mv->feed) || !std::isfinite(mv->rpm) ||
            !std::isfinite(mv->rpmMax)) {
            return XN_BAD_PARAM;
        }
    }
    *out = sEffectiveFeed(mv, tool, spindle, feedOverride, capped);
    return XN_OK;
}

/**
 * @brief 汇总一条刀路的工时链。[STABLE]
 * @param[in]  part 所属分区号（用于校验 `opts` 内句柄的分区归属）。
 * @param[in]  opts  选项（`structSize` 必须为 `sizeof(XnSimTimeOpts)`；可空 = 全部默认）。
 * @param[in]  tp   刀路（只读）。
 * @param[out] out  接收工时分解（`structSize` 必须为 `sizeof(XnSimTimeBreakdown)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_WRONG_PARTITION `opts` 内的机床 / 刀具句柄不属本分区。
 * @retval XN_STALE_HANDLE `opts` 内的机床 / 刀具句柄悬空。
 * @note **工时链的六段**：① 切削 = Σ(段长 / 实际进给)，其中空切单列；② 换刀 =
 *       `toolChangeSec` × 换刀次数（ATC）；③ 定向 = `orientSec` × 定向次数
 *       （机床 `spindle.orientable` 非 0 时定向次数 = 换刀次数）；④ 快移 =
 *       Σ(段长 / 快移速率)；⑤ 定位稳定 = `settleTimeMs` × 定位事件数
 *       （取自 `XnMachine.settleTimeMs`）；⑥ 合计 = ①+②+③+④+⑤。
 * @note **定位事件的来源**由 `settleOnRapid` / `settleOnLead` / `settleOnToolChange`
 *       三个开关分别控制（快移后 / LEAD 段后 / 换刀后），事件数落在
 *       `nSettleEvents`；机床无 `settleTimeMs`（或无机床）时该段工时为 0，
 *       **事件数仍如实给出**——不得读成"没有稳定事件"。
 * @note **换刀与定向时间是选项而非机床字段**：缺省为 0（**不计**），此时
 *       `nToolChanges` 仍如实给出次数，报告据此显示"换刀 N 次，换刀时间未计入"。
 * @note **快移速率的缺省取法**：`opts->rapidRateMmPerMin` 为 0 时，由机床
 *       `limit.rapidMax` 的**各线性轴最小值**推导（旋转轴单位为度/分，不参与）。
 *       取最小值是**保守**的：快移是多轴联动的合成速度，按最慢轴估只会让工时
 *       偏高，不会偏低。
 * @note **空切判别**由 `opts->airCut` 回调提供（权威在材料模块）；回调为空时
 *       **不区分**空切（全部计入切削段），**不报错**。
 * @note **检出问题 ≠ 执行失败**：本入口不产生任何问题分类，空切只是工时链的
 *       一个分段，**不**返回 `XN_SIM_FAULT`。
 * @note **进给倍率非有限 ⇒ 工时显式失真**（D-89 ③）：归一后的倍率（含被采纳
 *       的机床 `feedOverride`）非有限时，切削段的实际进给**未知** ⇒ 该段工时
 *       按 **NaN** 计入 ⇒ `cutTimeSec` / `totalTimeSec` / `minActualFeed` /
 *       `avgActualFeed` 皆为 NaN ⇒ **这份工时不可用于报价**。**不得**把 NaN
 *       夹回 0（那是"静默低估"，D-89 ③ 要消灭的错数）或 1.0（那是"掩盖问题"），
 *       两种做法均已被否决。快移 / 换刀 / 定向 / 稳定四段与倍率无关，仍**如实
 *       给出**；`cutLength` 等**长度**量也仍如实给出（长度是已知量）。
 * @note 本入口**不因倍率非有限而报错**（而把 NaN 传播出去）：报错会把快移 /
 *       换刀 / 稳定这些**仍可算**的段一并丢掉；NaN 总工时已经足够醒目
 *       （"这份工时不可用"），且另有**一条诊断**指明原因。
 */
XnStatus XnSimTime_Compute(int32_t part, const XnSimTimeOpts* opts,
                           const XnToolpath* tp, XnSimTimeBreakdown* out)
{
    if (tp == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnSimTimeBreakdown))) {
        return XN_BAD_PARAM;
    }

    // ── 选项归一 + 实体读取 + 有限性判据（**与逐工位入口共用同一份**）──────
    //
    // 归一逻辑（选项 / 实体 / 倍率 / 速率 / 诊断）**一字未改**，只是搬进了
    // 内部函数 `sPrepareTime` ⇒ **整条**与**逐工位**两个入口**共用一份归一**
    // ⇒ 两者的工时**逐段同源**（硬要求）。
    XnTimeCtx ctx = {};
    const XnStatus stPrep = sPrepareTime(part, opts, "XnSimTime_Compute", &ctx);
    if (stPrep != XN_OK) {
        return stPrep;   // 失败路径不改写调用方出参
    }

    // ── 逐 Move 推进（**整条**归集：全部记进 `acc[0]`）──────────────────────
    //
    // 主循环与后处理**已搬进**内部函数 `sAccumulateTime` / `sDeriveTotals`
    // ⇒ **整条**与**逐工位**两个入口**共用同一套工时算法**（硬要求：两种模式
    // **同一段 Move 的工时贡献逐位相等** —— 不是"两套近似"）。
    XnTimeAccum acc = {};
    XnSimTimeIssue topAir[XN_SIM_TIME_TOP_AIR_MAX] = {};
    int32_t nTopAir = 0;
    const XnStatus stAcc = sAccumulateTime(tp, ctx, &acc, 1, false, topAir, &nTopAir);
    if (stAcc != XN_OK) {
        return stAcc;   // 失败路径不改写调用方出参
    }
    const XnTimeTotals t = sDeriveTotals(ctx, acc);
    const int32_t nOrientEvents = ctx.orientable ? acc.nToolChanges : 0;

    // ── 写回（成功路径一次性写全；失败路径不改写调用方出参）──────────────
    out->fault = XN_SIM_OK;
    out->nMoves = acc.nMoves;
    out->nCutMoves = acc.nCutMoves;
    out->nRapidMoves = acc.nRapidMoves;
    out->nDrillMoves = acc.nDrillMoves;
    out->nToolChanges = acc.nToolChanges;
    out->nOrientEvents = nOrientEvents;
    out->nSettleEvents = acc.nSettleEvents;
    out->nAirCutMoves = acc.nAirCutMoves;
    out->nSpeedCapped = acc.nSpeedCapped;
    out->nTopAirCut = nTopAir;
    out->cutLength = acc.cutLength;
    out->rapidLength = acc.rapidLength;
    out->cutTimeSec = t.cutTimeSec;
    out->airCutTimeSec = t.airCutTimeSec;
    out->materialCutTimeSec = t.materialCutTimeSec;
    out->rapidTimeSec = t.rapidTimeSec;
    out->toolChangeTimeSec = t.toolChangeTimeSec;
    out->orientTimeSec = t.orientTimeSec;
    out->settleTimeSec = t.settleTimeSec;
    out->totalTimeSec = t.totalTimeSec;
    out->minActualFeed = t.minActualFeed;
    out->avgActualFeed = t.avgActualFeed;
    for (int32_t i = 0; i < nTopAir; ++i) {
        out->topAirCut[i] = topAir[i];
    }
    for (int32_t i = nTopAir; i < XN_SIM_TIME_TOP_AIR_MAX; ++i) {
        out->topAirCut[i] = XnSimTimeIssue();
    }
    return XN_OK;
}

/**
 * @brief 逐工位分解整条刀路的工时（**单遍累加**）。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  opts 时间选项（**可空** = 用缺省；口径与 `XnSimTime_Compute` **同款**）。
 * @param[in]  tp   刀路（只读）。
 * @param[out] buf  接收逐工位结果（**调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap  `buf` 的容量（元素数；**0** = 只取工位数）。
 * @param[out] n    接收工位数（成功时为已写入数；溢出时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容**不得依赖**。
 * @retval XN_BAD_PARAM 参数非法或 `opts->structSize` 不符。
 * @retval XN_WRONG_PARTITION `opts` 内的机床 / 刀具句柄不属本分区。
 * @retval XN_STALE_HANDLE `opts` 内的机床 / 刀具句柄悬空。
 * @note **口径与 `XnSimTime_Compute` 同款**：同一份归一（`sPrepareTime`）、同一
 *       段长 / 有效进给 / 快移速率 / 定位稳定判据、同一套累加（`sAccumulateTime`）
 *       与同一套导出公式（`sDeriveTotals`）⇒ **同一段 Move 的工时贡献逐位
 *       相等**（**不是"两套近似"**）——这是本入口的硬要求。
 * @note **单遍**：**一次遍历整条刀路**，把每条 Move 的段工时记到它**所属的
 *       工位**上 ⇒ **不丢任何段**（宿主侧切片会丢掉被切那条段首条 Move 的工时）。
 * @note **工位划分与门面 `XnSim_RunStations` 逐位一致**：IR 里的
 *       `XN_LINK_STATION` 标记**按索引升序**出现 ⇒ 第 j 个标记**开启**第 j 个
 *       工位（0 起）⇒ **n 个标记 = n 个工位**；**第一个标记之前**的那段刀位归
 *       **第 0 工位**；**零标记 ⇒ 工位数 = 1**（整条刀路归工位 0）。判据与门面
 *       **共用同一份实现**（`src/Sim/StationIndex.h`）⇒ 两处**不可能**分叉。
 * @note **"只取工位数"模式**：`buf == NULL` ⇒ 只做**数工位**这一遍，把工位数
 *       写入 `*n` 并返回 `XN_OK`（**不**读机床 / 刀具 ⇒ 该模式**不产生**句柄
 *       类错误；同 `XnSimReport_Serialize` 的"长度查询"口径）。
 * @note **两段式失败契约**：`cap` 不足 ⇒ `XN_OVERFLOW` + `*n` 写**需求数** +
 *       `buf` **一个字节都不写**（内容**不得依赖**）；其余失败**不写** `*n`
 *       与 `buf`（写 0 与"没有工位"不可区分）。
 * @note **各工位之和与整条工时不是逐位相等**：整条是 `((t1+t2)+t3)+…` 的单
 *       累加器，各工位是**各自**的累加器 ⇒ **求和结合律不同** ⇒ **至多差
 *       1 ULP 量级** ⇒ 调用方比较**不得**用零容差（用 `1e-12` 之类的绝对容差
 *       即可）。
 * @note **本入口只做工时，不做材料**：材料口径**不可按段分解**（"切到料 / 空切"
 *       判定依赖**跨 Move 的去除历史**，D-174）⇒ 材料必须**整条算一次**。
 * @note **`buf[i].structSize` 由本入口写入**（调用方**无须预置**；同
 *       `XnGougeStationResult` 的口径）⇒ 本入口**不**校验它。
 * @see XnSimTime_Compute
 * @see XnSim_RunStations
 */
XnStatus XnSimTime_ComputeStations(int32_t part, const XnSimTimeOpts* opts,
                                   const XnToolpath* tp,
                                   XnSimStationTime* buf, int32_t cap, int32_t* n)
{
    if (tp == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    if (cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    if (opts != nullptr && opts->structSize != static_cast<int32_t>(sizeof(XnSimTimeOpts))) {
        return XN_BAD_PARAM;
    }

    // ── 阶段 ①：数工位（**只扫不写**）────────────────────────────────────
    //
    // 工位数 = max(`XN_LINK_STATION` 标记数, 1)（**零标记 ⇒ 1**：整条刀路归
    // 工位 0；与门面 `XnSim_RunStations` **同一份判据** ⇒ `src/Sim/StationIndex.h`）。
    int32_t nMark = 0;
    const XnStatus stCount = sCountStationMarks(tp, &nMark);
    if (stCount != XN_OK) {
        return stCount;   // 失败路径不改写调用方出参（`*n` 一个字节都不动）
    }
    const int32_t nStations = xn_sim_station::StationTotal(nMark);

    // ── 阶段 ②：容量检查（**两段式失败契约**）──────────────────────────
    if (buf == nullptr) {
        // **只取工位数**（长度查询；同 `XnSimReport_Serialize` 的口径）：只做
        // 阶段 ① ⇒ 不读机床 / 刀具 ⇒ 该模式**不产生**句柄类错误。
        *n = nStations;
        return XN_OK;
    }
    if (cap < nStations) {
        *n = nStations;      // **需求数**（`XN_OVERFLOW` 必须写出需求数）
        return XN_OVERFLOW;  // `buf` 内容**不得依赖**（本实现**一个字节都不写**）
    }

    // ── 阶段 ③：工时核算（**一次遍历整条刀路**；逐 Move 记到它所属的工位）──
    XnTimeCtx ctx = {};
    const XnStatus stPrep = sPrepareTime(part, opts, "XnSimTime_ComputeStations", &ctx);
    if (stPrep != XN_OK) {
        return stPrep;   // 失败路径不改写调用方出参
    }
    // 逐工位累加器（**临时 Arena**；分配失败**如实报** `XN_OOM`）
    XnArena* owned = nullptr;
    XnStatus st = XnArena_Create(&owned, nullptr);
    if (st != XN_OK) {
        return st;
    }
    XnTimeAccum* accs = nullptr;
    st = XN_ARENA_NEW(owned, XnTimeAccum, nStations, &accs);
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return st;   // `XN_OOM`：如实上报，**不静默降级**
    }
    /* 逐工位模式**不记**最严重空切的定位记录（该记录**无逐工位的公共面**）⇒
       `topAir` 传空 ⇒ **不影响任何工时数字**（记录只是定位信息，不是工时）。 */
    const XnStatus stAcc = sAccumulateTime(tp, ctx, accs, nStations, true, nullptr, nullptr);
    if (stAcc != XN_OK) {
        XnArena_Destroy(owned);
        return stAcc;   // 失败路径不改写调用方出参
    }

    // ── 阶段 ④：写回（**成功路径一次性写全**）────────────────────────────
    for (int32_t k = 0; k < nStations; ++k) {
        const XnTimeTotals t = sDeriveTotals(ctx, accs[k]);
        buf[k].structSize = static_cast<int32_t>(sizeof(XnSimStationTime));
        buf[k].station = k;
        buf[k].nMoves = accs[k].nMoves;
        buf[k].nCutMoves = accs[k].nCutMoves;
        buf[k].cutTimeSec = t.cutTimeSec;
        buf[k].totalTimeSec = t.totalTimeSec;
    }
    *n = nStations;
    XnArena_Destroy(owned);
    return XN_OK;
}
