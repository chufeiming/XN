/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Sim.cpp
 *  模块:   sim（L9 仿真与验证） / sim（仿真门面）
 *  职责:   仿真门面的时间轴推进、统计汇总与三个对外入口的编排
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **门面是聚合入口，不是几何引擎**（`Sim.h` 的定位）。本文件只做三件事：
 *      ① **时间轴与统计**（纯簿记，不依赖几何，真做）；② **阶段编排**（按依赖
 *      顺序推进各仿真阶段，并把"哪些阶段没跑"如实披露到门面报告）；③ **参数
 *      校验**（版本化结构的 `structSize`、句柄归属、容量一致性）。
 *
 *      **"没检"与"检过且没问题"必须可区分**（D-18）。故本门面守三条纪律：
 *      ① 覆盖位**被置位 ⟺ 该检查确实执行过**；没做的检查**不置位**，绝不以
 *         "零值顶替"冒充"已检查"；② 因能力缺失而未执行的检查计入 `nSkipped`，
 *         报告因此被显式标注为**不完整**；③ 能力缺失时 `fault` 置
 *         `XN_SIM_OTHER`（"其它"），调用方据此知道这份报告**不可作最终依据**。
 *
 *      **检出过切 / 检出碰撞都不是错误码**（全局铁律）：过切与碰撞是"**成功执行
 *      并告警**"，走 `rep->nGouge` / `rep->nClash` 与覆盖位，**不**走
 *      `XN_SIM_FAULT`。只有"检查本身跑不起来"才是失败。
 *
 *      **过切校核（D-145；`XnSim_CheckGougeEx`）——"高度场可判"的两类已落地**：
 *      旧入口 `XnSim_CheckGouge` 的签名里**没有残料模型** ⇒ "刀刃是否越出毛坯"
 *      **无从判定** ⇒ 它保持**诚实桩**（`XN_NOT_IMPLEMENTED`，**一个字节未改**）；
 *      新入口**显式**收残料模型与刀具 ⇒ 可判 ① **刀刃包络越出毛坯 XY 包络**
 *      （以刀尖为中心、半径 `r = 刃径/2` 的圆盘 ⇒ **切空 / 撞夹具侧**）与
 *      ② **刀尖穿出毛坯底面**（刀尖 Z 低于毛坯底面 ⇒ **下扎过深 / 顶到夹具底座
 *      侧**）（**纯算术、不需 XK**）；**保守方向**（D-98：宁可多报不可漏报）取
 *      "**越出即命中**"，**贴边不算越界**（**严格不等号** ⇒ `==` 边界**不**命中）。
 *      判据细则、覆盖位 `XN_CLASHCOV_GOUGE_STOCK` 的**置位**语义（D-18）与
 *      "未判定"vs"已判定且干净"的**可区分性**，**逐条**见 `XnSim_CheckGougeEx`
 *      的 `@note`（**唯一**出处；"刀刃是否越出**工件成品面**"那一类**不置**覆盖位
 *      且计入 `nSkipped` ⇒ 报告被显式标注为**不完整**）。
 *
 *      **多工位刀路的"全检语义"（W112-A / W123 / W131）**：覆盖位**被置位 ⟺ 该
 *      检查确实执行过**（D-18）⇒ **多工位**下该判据收紧为"**每个工位段都判过**"。
 *      本文件三个入口的分工：① `XnSim_CheckGougeEx`（**旧入口**，只收**一份**包络
 *      与**一把**刀 ⇒ **多工位下**覆盖位**恒不置位**（能力缺失：缺每工位的包络与
 *      刃径）⇒ 全检**兑现不了**；`nSkipped` **+1**（计数是**项**不是**工位数** ⇒
 *      只 +1；**归因不可得**）⇒ **命中照常产出**（D-98）；**单工位（零标记）⇒ 逐字节
 *      不变**）；② `XnSim_CheckGougeStations`（**每工位一份**包络与**一把**刀 ⇒ 覆盖位
 *      在**全部工位都判过**时**才**置位 ⇒ "全检语义"**首次可兑现**；**旧入口一个字节
 *      未改** ⇒ 旧入口行为**逐字段不变**）；③ `XnSim_RunStations`（**门面级**；
 *      **请求结构体打包**——参数 > 5 ⇒ 用结构体，同 `XnRemoveRequest` 先例；**旧入口
 *      `XnSim_Run` 一个字节未改**）⇒ **复用** W123 的三个内部件（`sCountStations` /
 *      `sPrepareStations` / `sJudgeStations` **一字未改**）⇒ 与
 *      `XnSim_CheckGougeStations` **逐位一致**（**不另写一套**）。
 *      **工位归属**（W123 的口径裁定）：IR 里的 `XN_LINK_STATION` 标记**按索引升序**
 *      出现 ⇒ 第 j 个标记**开启**第 j 个工位（0 起）⇒ **n 个标记 = n 个工位**；
 *      **第一个标记之前的那段刀位归第 0 工位**（L8 给那一段的工位号**标签**是 −1，
 *      **归属**归第 0 工位）⇒ 刀路里的**每一条**切削 Move 都**有且只有一个**主人
 *      ⇒ "全检"**不会**留下**没判**的刀位（否则覆盖位会谎报"已检且干净" ⇒ D-18）。
 *      工位号由**本层自数** IR 里的 `XN_LINK_STATION` 标记（**不依赖** L8 的
 *      `XnIkMoveSolve.station`——仿真不必然先跑 IK；口径与 L8 **一致**：标记之前 =
 *      −1、标记本身及其后 = 该工位号，0 起）。
 *      **门面级与 W123 的两处刻意差异**（登记在案）：① **零标记 ⇒ 整条刀路归工位 0**
 *      （工位数 = 1）——W123 的"零标记 ⇒ 无工位可判"是**低层**入口的口径；门面级
 *      必须能把**单工位**刀路也纳入"全检"口径，否则单工位刀路在门面上**永远不置**
 *      覆盖位。② **工位数必须与刀路一致**（`nStations` == 工位数）——**不裁剪、
 *      不投影、不静默忽略**：少给 ⇒ 有工位段**无人判**而覆盖位仍可能置位 ⇒ 谎报
 *      "已检且干净"（D-18 反例）；多给 ⇒ 多出来的工位**并不存在**。
 *
 *      **族内口径订正（W134 / D-167）——两处行为变更**：① **句柄悬空 ⇒ 原样传播
 *      `XN_STALE_HANDLE`**（此前把悬空**归一**为 `XN_BAD_PARAM`，私有助手
 *      `sStaleToBadParam` **已删**）⇒ 与**同族**入口（`XnSim_Run` /
 *      `XnSim_CheckGougeEx` / `XnSim_CheckGougeStations`，它们都**原样传播**）口径
 *      **一致**；**跨分区仍是 `XN_WRONG_PARTITION`（不动）**：D-58 / D-69 ——
 *      "**属别的分区**"与"**未登记**"是**两回事**（两种病因）⇒ 归一会把两者混成一
 *      种 ⇒ 定位信息丢失。② **空刀路 / 体素分辨率过高 ⇒ 写 `rep->fault`**
 *      （`XN_SIM_INPUT` / `XN_SIM_MEMORY`）⇒ 与 `XnSim_Run` **同款** ⇒ 失败**细分
 *      原因可得**。⚠️ **写 `rep->fault` 不违反**失败契约：两段式失败契约里的"失败路径
 *      不改写调用方出参"指的是**其它**出参（`out` / 命中缓冲 / `rep` 的**其它**字段），
 *      **不含**失败原因出参 `rep->fault`——**它就是契约的一部分**
 *      （`Sim.h` 的 `XnSimReport.fault` 字段；本文件头「不变量」段的同款表述）
 *      ⇒ **别把"失败路径不写 `rep`"当成通用纪律**（那是误读）。
 *
 *      **工时与材料：只做"过切那一半"**（W128 的两条陷阱）：① 工时**仍按整条刀路
 *      算一次**（复用 `sRunTimeline` ⇒ 与旧入口**同口径**；**不做**逐工位工时 ⇒ 不
 *      触发"切片式分段每段首条长度恒 0 ⇒ 工时少算"的陷阱）；② 材料仍按整条刀路
 *      （XK 未接入 ⇒ 未执行 ⇒ 计入 `nSkipped`）。**两套工时口径并存**（门面私有
 *      `sRunTimeline` vs 公共 `XnSimTime_Compute`）：W130 的**只读差分实测**已查实
 *      二者**算法同源**（同输入 8/11 组**逐位相同**），差别只在**旋钮面** ⇒ **仍
 *      未统一**（统一方向已定、执行押后到下一版本，见 23 篇 D-166 ②）。
 *
 *      **负责人已裁 / 契约既定**（23 篇 D-150 ②）：① `XnSim_CheckGougeEx` 把"工件
 *      成品面"那一类计入 `rep->nSkipped = 1`（**保守方向**：宁可多报"报告不完整"，
 *      不可让调用方把"已检且干净"读成"没有过切"）⇒ ⇒ **已批准**（D-150 ①）⇒
 *      **实现即 `rep->nSkipped = 1`**（**当前已是**；"该类不计入"是**未采**的备选，
 *      要改只需**一行**，**覆盖位语义不变**）。② `XnSim_RunStations` 的
 *      `out == NULL`（"只取汇总"）时 `outCap` 必须为 0（否则"容量非零却无缓冲"
 *      自相矛盾 ⇒ `XN_BAD_PARAM`），而 `nStations` 可 > 0（逐工位明细**不外泄**、
 *      只出汇总）；`out != NULL` 时 `outCap < nStations` ⇒ `XN_BAD_PARAM`
 *      （**不截断**——截断会让调用方看不到"哪些工位判过" ⇒ 覆盖位语义被架空）
 *      ⇒ ⇒ **契约既定**（**非待裁项**）。
 *
 *      **工时与统计的口径**（本组自洽实现；**与公共端算法同源**——W130 实测同输入
 *      8/11 组**逐位相同**，见缺口 ③）：
 *      ① 段长：直线段取前后点距离，圆弧/螺旋段取 `radius × |Δθ|`（Δθ 为起止
 *         点相对圆心的方位角差，带符号小角差，**不用 acos**），摆线段取弦长；
 *      ② 切削时间 = Σ(段长 / 实际进给)，实际进给按 `Sim/Time.h` 的公式反算
 *         （恒线速段遇 `rpmMax` 封顶时按实际转速折算，并计入 `nSpeedCapped`）；
 *      ③ 快移时间 = Σ(段长 / 快移速率)，快移速率取机床 `limit.rapidMax` 的
 *         **各线性轴最小值**（保守：宁可高估工时）；**无机床时该段不可算**，
 *         置 0 并在文件头登记（**不用假定的快移速度糊一个数出来**）；
 *      ④ 定位稳定时间 = 机床 `settleTimeMs` × 定位事件数（快移后 / 进退刀后
 *         各计一次，换刀后不计）；⑤ 主轴转数 = Σ(rpm / 60 × 该段工时)。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **门面级选项缺几何后端注入点**：`XnSimOpts`（`Sim.h`）只有
 *         `hits` / `capHits`，**没有** `backend`；而 `XnSimClashOpts`
 *         （`Clash.h`）有 `backend`。⇒ 门面级的 `XnSim_CheckClash` 与
 *         `XnSim_Run` 的碰撞段**无法注入几何后端**，本组只能交付
 *         `XnSimClash_Check`（`Clash.cpp`）这一层的真实实现。待裁：`XnSimOpts`
 *         尾部追加 `const XnSimClashBackend* backend` 与 `XnHandle tool`。
 *      ② **门面级过切检测的"工件成品面"一类仍缺注入点**：`Sim.h` 的过切检测
 *         需要"刀尖轨迹扫掠管 vs 工件"的点-体包含判定，而 `Clash.h` 的静态
 *         组件查询模型（半径/长度/偏置）**表达不了扫掠管**（扫掠管沿轨迹反向
 *         延伸，`compOffset` 无负值语义）。⇒ **"高度场可判"的两类已落地**
 *         （`XnSim_CheckGougeEx`：毛坯包围盒 + 刃径 ⇒ 纯算术，**不需 XK**）；
 *         **"越出工件成品面"那一类仍是诚实缺口**（该类**不置**覆盖位 ⇒ 调用方
 *         知道"这一类根本没检"）⇒ 待裁：为过切单列一个扫掠体查询契约（XK 侧）。
 *      ③ **工时模块：已落地**（本段原注记"工时模块尚未落地"**整段过期**，W131 依
 *         D-166 ② 裁② 订正）：`src/Sim/Time.cpp` **早已实现**
 *         `XnSimTime_Compute` / `XnSimTime_EffectiveFeed(Ex)`，且**已在 ABI 基线**
 *         （`docs/ABI/XN_0.2.0-abi.txt`）里 ⇒ **公共工时入口是现成的**（顺带确认：
 *         公共头 `Time.h` 的 `@note` 与实现**逐条兑现** ⇒ **过期的只是本段**）。
 *         **本文件与公共端的关系（W130 只读差分实测）**：二者**不是两套算法，而是
 *         "一个算法 + 两套输入面"** —— 同输入下 **8/11 组**场景的 `cutTimeSec` /
 *         `totalTimeSec` **逐位相同**（Δ 恒为 `+0.000000000000e+00 s`）；**所有差值
 *         都来自旋钮面不同**（快移倍率 / 换刀时长 / 定向时长 / 钻孔口径 /
 *         `ARC_MORPH` 的 `nSpeedCapped` 计数 / 非有限入参口径），**不是**算法不同。
 *         **仍未统一**（待裁部分**仍有效**）：统一方向**已定**为"以公共
 *         `XnSimTime_Compute` 为**唯一权威**"（D-166 ② 裁①-a），但统一**属破坏性/
 *         行为变更批** —— **A** `ARC_MORPH` 的 `nSpeedCapped` 会变既有数值；
 *         **B** 门面缺换刀/定向旋钮 ⇒ **不能追加 `XnSimOpts`**（精确 `structSize`
 *         + D-153 ③）⇒ 须**新结构体 + 新入口**（**动公共头**）；**C** 非有限入参
 *         口径**相反**（门面 `XN_BAD_PARAM` vs 公共 NaN + 诊断）⇒ 选公共端须改
 *         `Sim.h` 的 `@retval` ⇒ **归下一版本**执行（D-166 ② 裁①-b）。
 *         ⚠️ **A 已由 W168 执行（D-197 ③）**：门面的切削口径改为**白名单**
 *            ⇒ `ARC_MORPH` 不再计入 `nSpeedCapped` ⇒ **"A"不再是未统一项**；
 *            **B / C 仍未统一**（**仍有效**）。
 *      ④ **残料权威更新在本构建不可用**：`XnRemove_Apply` 的推进引擎依赖真实
 *         几何（扫掠体 ∩ 毛坯的布尔差集），XK 未接入 ⇒ 门面在调用方要求
 *         `updateStock` 时**返回 `XN_NOT_IMPLEMENTED` 且不写残料**——**绝不**
 *         静默降级为"按名义余量清根"（06 篇 §4.6）。
 *      ⑤ **三个选项此前"声明了从不读"（rev2 关闭）**：`voxel` / `checkHolder` /
 *         `parallel` 原先只写在默认值里，仿真路径**从不读它们** ⇒ 体素分辨率、
 *         刀柄检查开关与并行档位全是**假开关**。rev2 把三者接进本门面：
 *         ① `voxel` = **残料/干涉判定的分辨率**（**用户单位 µm**，内部按 mm 核算）：
 *            本门面据此核算网格规模，**分辨率过高 ⇒ `XN_SIM_MEMORY`**
 *            （"体素分辨率过高"正是该分类的语义，见 `Sim.h`）；
 *            0 = 按模型自动派生（按残料包围盒的最长边派生格数）。
 *         ② `checkHolder` = **刀柄/主轴头碰撞检查是否在请求集内**：关闭时该检查
 *            **不是"因能力缺失而未执行"**，故**不计入** `nSkipped`（该计数只计
 *            "因能力缺失而未执行"的检查项）；开启时该检查被请求但本门面无几何
 *            后端 ⇒ 计入 `nSkipped` 并如实披露。
 *         ③ `parallel` = **并行档位**：本门面**只有串行档** ⇒ 请求 > 1 时
 *            **显式拒绝**（`XN_NOT_IMPLEMENTED`，MILD），**不**"接住请求照样
 *            串行跑"（那会让调用方以为并行档已生效）。P6：并行档落地后结果必须
 *            与串行**逐位一致**。
 *      ⑥ **`voxel` 的用户单位由 mm 改为 µm（D-63 裁决，D-91 补落地）**：
 *         裁决写进了台账却**从未在代码里落地**（头注与 `sResolveVoxel` 都按 mm
 *         解释）⇒ 用户最细只能给 1 mm ⇒ φ0.5 以下的小刀具在干涉判定网格里
 *         **根本不可表达**（等于"承诺了分辨率却只给到 1 mm"）。现补落地：
 *         用户值按 **µm** 解释，**转换点唯一**（`sResolveVoxel` 的用户值分支，
 *         µm → mm）；**内部量纲仍是 mm** ⇒ **自动派生路径逐位不变**；
 *         `int32_t` 不变 ⇒ **零 ABI**（类型与字段偏移均未动）。
 *         **反向风险（登记在案）**：旧调用方传入的 mm 值会被当成 µm（放大 1000 倍
 *         ⇒ 网格细 1000 倍 ⇒ 必然触发 `XN_SIM_MEMORY`）——但本项目**未发布、
 *         无外部调用方**（全仓亦无任何调用方设置 `voxel`）⇒ 现在改零成本；
 *         且失败是**显式报错**（非静默错算）。**发布后此项即 ABI 语义冻结项，
 *         不可再改。**
 *
 *      **「变更」表按 01 篇:323 收敛为「日期 + rev + 一句话」**（W185）：盒式头的「变更」
 *      字段**一行一条**（模板见 01 篇:309-310）⇒ **每波每文件的盒式头增量由 +9.73 行
 *      降到 +1 行**（+9.73 是 W182 对最近 30 个提交的实测值）。每条改动的**细节**
 *      （判据 / 数值 / 边界 / 裁决号 / 坑的成因）**不因收敛而消失** ⇒ **逐条迁到本
 *      文件正文**的「历次修订要点」段（**同一文件内**，**不指向别的文件**）；该段与
 *      「变更」表**一条对一条**（可机械核对）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、tool/tool、machine/machine、
 *           motion/toolpath、setup/setup、setup/stockquery、sim/sim、sim/remove、
 *           sim/clash
 *  导出:   XnSim_Run、XnSim_RunStations、XnSim_CheckGouge、XnSim_CheckGougeEx、
 *          XnSim_CheckGougeStations、XnSim_CheckClash
 *  不变量: 成功路径下出参被完整写入；失败路径不改写调用方出参（`rep->fault`
 *          作为失败原因出参除外）；同一刀路 + 同一机床 ⇒ 逐位相同的统计；
 *          统计遍历一律按 Move 序号升序；**覆盖位被置位 ⟺ 该检查确实执行过**
 *          （D-18）；**覆盖位的"全检语义"**（W112-A）：多工位刀路（IR 含
 *          `XN_LINK_STATION` 标记）下，只有**每个工位段都判过**才置
 *          `XN_CLASHCOV_GOUGE_STOCK` ⇒ 只给**一份**毛坯包络与**一把**刀时
 *          **不置位**（"没判全"绝不读成"已检且干净"）；**逐工位入口**（W123）：
 *          `out[i].judged == 1` **当且仅当**该工位**有真实包络与刃径**且**已判过**
 *          （缺包络或缺刀 ⇒ `judged = 0` ⇒ **不得**读成"干净"）；工位按**索引升序**
 *          遍历、命中按 **Move 序号升序**产出 ⇒ 同一输入**逐位可复现**（P6）
 *  线程:   ctx-confined（只读刀路；结果与串行逐位一致，见 P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev18 **W198（D-109 ③）：清掉本文件 **9 处**直接读 `XnMove`
 *                    枚举字段的读点**——**台账待办「`Sim.cpp` 9 处直接读枚举未
 *                    卫生化」**（D-167 ③ ⑥ / D-203 ③ 5 / D-206 ⑥ 7 / D-207 ⑤ 8）
 *                    本波**查实仍存在**并**就地修掉**。`XnMove` 是**公共结构体**
 *                    ⇒ 宿主**可以**构造 ⇒ 其枚举字段属**引擎外**的值 ⇒ 越界值
 *                    **一读即 UB** ⇒ "先读再判"的守卫**自身**成了缺陷。处置：
 *                    ① `sIsGougeJudged` 的形参由**按值** `XnMoveKind` 改 **const
 *                    引用**（D-118 ① 的既定修法）⇒ 体内改 `switch
 *                    (xn_sim_station::EnumRaw(kind))` ⇒ **4 处**调用点
 *                    （`sIsGougeJudged(mv->kind)`）**不再触发** lvalue-to-rvalue
 *                    转换；② `sEffectiveFeed` 的 `mv->speedMode`（**1** 处）、
 *                    `sRunTimeline` 的 `switch (mv->kind)`（**1** 处）与两处
 *                    `mv->kind == …` 比较（**3** 处）一律改**按位取值**
 *                    （复用层内内部头 `src/Sim/StationIndex.h` 的
 *                    `xn_sim_station::EnumRaw` ⇒ **不新增第二份**"按位取值"）。
 *                    **合计 9 处**（`mv->kind` **8** 处 + `mv->speedMode` **1** 处）
 *                    ⇒ 与台账的"9 处"**逐字对上**。**零行为变化**（可证，非
 *                    "大概"）：IR 写入门 `XnToolpath_Push` 已按 `sMoveEnumsInDomain`
 *                    把**全部 6 个**枚举字段收口在值域内（`src/Motion/Toolpath.cpp`
 *                    的 `sMoveEnumsInDomain` + `:729`），且 `XnToolpath` 是**不透明**
 *                    容器 ⇒ 宿主**无法**绕过写入门 ⇒ **全部可达输入**上两种写法
 *                    逐 case 等价 ⇒ **移除 UB 面，不是新增行为**（论证方式同 W167
 *                    的 `src/Sim/SegmentLength.h`）。**零 ABI**：公共头**一字未动**。
 *      2026-10-21  rev15 **W168（D-197 ③）：门面的切削口径由排除法改白名单**，与公共工时层逐字相同
 *      2026-10-21  rev16 **W173：「切削类」判据提到层内内部头 `src/Sim/CutKind.h`**，三处共用一份
 *      2026-10-21  rev17 **W176：盒式头「说明」段去重压缩**（纯注释、零行为变化、零 ABI）
 *      2026-10-21  rev14 **W167（D-174 ⑥）：段长 / 弧长算法提到层内内部头 `src/Sim/SegmentLength.h`**
 *      2026-10-21  rev13 **D-187 ①（订正）：进给倍率解析删去「负数 ⇒ 不缩放」特例**，`<= 0` ⇒ 取机床默认
 *      2026-10-21  rev12 **W153（D-183 ①②）：门面层兑现「取机床默认」的缺省来源**（时间层签名一字未改）
 *      2026-10-21  rev11 **W146：工位划分判据提到层内内部头 `src/Sim/StationIndex.h`**（行为零变化）
 *      2026-10-21  rev10 **W134 / D-167：族内口径订正（两处行为变更）**——悬空句柄原样传播 + 空刀路写 `rep->fault`
 *      2026-10-21  rev9  **W131：订正文件头缺口 ③ 的过期注记**（D-166 ② 裁②；纯注记、零 ABI、零行为变化）
 *      2026-10-21  rev8  **W131：追加「门面级」的多工位入口 `XnSim_RunStations`**（新请求结构体 + 新入口）
 *      2026-10-21  rev7  **W123：追加「逐工位」过切校核 `XnSim_CheckGougeStations`**（新结构体 + 新入口）
 *      2026-10-20  rev1  初版（L9 仿真实现组：门面 / 时间轴 / 统计汇总）
 *      2026-10-20  rev2  **接通三个「写而不读」的选项**（D-50 派工：`voxel` / `checkHolder` / `parallel`）
 *      2026-10-20  rev3  **D-63 补落地 / D-91**：`voxel` 的用户单位由 mm 改为 µm（`int32_t` 不变 ⇒ 零 ABI）
 *      2026-10-20  rev4  **W94（第三类浮点入参审计）**：`XnSim_Run` 补 `opts->feedOverride` 的非有限守卫
 *      2026-10-20  rev5  **W99（D-145）：过切校核「高度场可判」两类落地**（新增 `XnSim_CheckGougeEx`）
 *      2026-10-21  rev6  **W112-A：多工位刀路的「全检语义」披露**（覆盖位按全检语义保持未置位）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Remove.h"

/* **层内内部头**（工位划分的**唯一**判据实现；**非公共头** ⇒ 不进 ABI 面）：
   用**尖括号**是因为 `src/` 已在各层目标的私有 include 路径上（`CMakeLists.txt`
   的 `target_include_directories(... PRIVATE .../src)`）⇒ 路径与 CWD 无关；
   尖括号写法**不进入** `tools/lint.py` 的 L001 引号 include 扫描（该规则只管
   **公共头路径前缀**白名单）⇒ 公共头的引用路径**一个未改**。
   ⇒ 本文件与 `src/Sim/Time.cpp` 的工位划分**共用同一份判据**（W146）。 */
#include <Sim/StationIndex.h>

/* **层内内部头**（段长 / 弧长算法的**唯一**实现；**非公共头** ⇒ 不进 ABI 面）：
   门面的私有时间轴与工时侧（`src/Sim/Time.cpp`）、材料侧（`src/Sim/Material.cpp`）
   **共用同一份**段长算法 ⇒ 三处**不可能**分叉（W167）。同样用**尖括号**
   （理由同上：路径与 CWD 无关，且不进 lint / depscan 的引号 include 扫描）。 */
#include <Sim/SegmentLength.h>

/* **层内内部头**（「切削类」判据的**唯一**实现；**非公共头** ⇒ 不进 ABI 面）：
   门面的私有时间轴与工时侧（`src/Sim/Time.cpp`）、材料侧（`src/Sim/Material.cpp`）
   **共用同一份**切削类判据 ⇒ 三处**不可能**再分叉（W173）。同样用**尖括号**
   （理由同上：路径与 CWD 无关，且不进 lint / depscan 的引号 include 扫描）。 */
#include <Sim/CutKind.h>

#include <cmath>
#include <math.h>
#include <string.h>

// ─────────────────────────────────────────────────────────────────────────────
//  历次修订要点（「变更」表的细节正本）
//
//  **为什么在这里**：盒式头的「变更」字段按 01 篇:323 收敛为「日期 + rev +
//  一句话」（模板见 01 篇:309-310）⇒ **每波每文件的盒式头增量由 +9.73 行降到
//  +1 行**（+9.73 是 W182 对最近 30 个提交的实测值）。每条改动的**细节**（判据 /
//  数值 / 边界 / 裁决号 / 坑的成因）**不因收敛而消失** ⇒ **逐条记在这里**。
//
//  **与「变更」表一条对一条**：下面每段以 `**revN / YYYY-MM-DD**` 起头 ⇒ 段数 =
//  「变更」表的条目数（可机械核对）。段内是该次改动的**独有事实**（只在这一条里
//  说过、**别处没有正本**的部分）；事实**已在本文件别处有正本**的条目 ⇒ 段内只写
//  **指针**（"正本在 …"），**不重复**。
//
//  **不指向别的文件**：本段是**同一文件内**的细节正本（"集中文档"方案已否）。
// ─────────────────────────────────────────────────────────────────────────────
//
// **rev15 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W168（D-197 ③ / 行为变更批）：门面的切削口径与公共工时层
//   对齐**——私有助手 `sIsCutting` 由**排除法**（≠ `RAPID` 且 ≠
//   `DWELL`）改为**白名单**，case 集合与公共端 `src/Sim/Time.cpp` 的
//   `sIsCutKind`（**刻意不含** `XN_MOVE_ARC_MORPH`）**逐字相同**
//   ⇒ `ARC_MORPH`（**只动 axis 不动 pt** ⇒ 不参与材料去除）不再算
//   切削类；判定走 `xn_sim_station::EnumRaw` **按位取值**（D-109 ③）。
//   **"非切削" ≠ "快移"**：快移分支判 `kind == XN_MOVE_RAPID` ⇒
//   `ARC_MORPH` 归"**其它**"⇒ 与公共端**逐类相同**。
//   **影响面（宿主可见）**：**仅** `XnSimReport.nSpeedCapped`（含
//   `ARC_MORPH` 的刀路上**减少其条数**，条件性）；**`cutTimeSec` /
//   `totalTimeSec` 逐位不变**（段长恒 0）⇒ **工时类输出零变化**；
//   其余统计逐项不变。**零 ABI**；公共端与公共头**一字未动**。
//
// **rev16 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W173：「切削类」判据提到层内内部头 `src/Sim/CutKind.h`**——本文件
//   `sIsCutting` 的本地副本**删除** ⇒ 三处**共用一份**（case 集合一字未改 ⇒ 零行为变化）
//
// **rev17 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W176：盒式头「说明」段去重压缩（纯注释、零行为变化、零 ABI）**——
//   重复叙述压缩为**摘要 + 指向正文 `@note` / 变更表 / 23 篇的指针**（事实**不丢**）⇒ 盒末 381 行
//
// **rev14 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W167（执行契约缺口 ⑥ / 台账 D-174 ⑥）：段长 / 弧长算法
//   提到层内内部头 `src/Sim/SegmentLength.h`**——本文件原先复制的
//   `sDist` / `sAzimuthDeg` / `sArcLength` / `sSegmentLength` **四份**
//   拷贝（与 `src/Sim/Time.cpp` / `src/Sim/Material.cpp` **逐份相同**）
//   收敛为**一份**实现 ⇒ 三处**不可能**再分叉；`kTwoPi` / `kRadToDeg`
//   / `kDegToRad` **随算法同迁**（**值的字面量一字不改** ⇒ 逐位不变）。
//   ① 本文件 `sSegmentLength` 的 `switch (mv->kind)`（**直接读枚举**）
//   **统一为按位取值** ⇒ 与另两份逐字一致；**零行为变化**（可证：IR
//   写入门 `XnToolpath_Push` 已按 `sMoveEnumsInDomain`
//   （`src/Motion/Toolpath.cpp:312-317` / `:626`）把 `kind` 收口在
//   值域内，且 `XnToolpath` 不透明 ⇒ 全部可达输入上两种写法等价）。
//   ② **刻意不动**：`sIsCutting`（排除法 ⇒ 把 `ARC_MORPH` 当切削类）
//   与工时 / 材料侧 `sIsCutKind`（白名单 ⇒ 不当）的**口径分叉**（已被
//   断言 R3 钉死）⇒ 属**待裁项**，本波**不改**（已在 `sIsCutting`
//   旁加注记，防下一个人"顺手统一"）。
//   ③ rev10 段里的 `sSegmentLength` / `sArcLength` 指**当时**的函数名，
//   现已搬到 `src/Sim/SegmentLength.h`（**历史条目不改写**）。
//
// **rev13 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **D-187 ①（订正）**：门面的进给倍率解析**删去「负数 ⇒
//   不缩放」特例** ⇒ 改为 **`<= 0` ⇒ 取机床默认**（机床无可用
//   默认 ⇒ 1.0 不缩放）⇒ **与工时层既有归一逐字同款**
//   （`src/Sim/Time.cpp`）⇒ **门面与直调不再分叉**（负数与 0
//   **同义**）。⚠️ **事实归属**：「`< 0` ⇒ 不缩放」是**负责人**在
//   D-183 ② 的**错规格**（从 D-89 ③ 顺手搬来，而 D-89 ③ 的语境是
//   **没有机床默认可回落**的旧纯函数入口）⇒ **组员照做** ⇒ **错在
//   规格，不在实现**。**行为影响面**：仅**负数 × 有机床（默认 ≠
//   1.0）**这一格变化（60 s ⇒ 120 s）；`0` 格与 `> 0` 格**逐位
//   不变**；**纯函数族** `XnSimTime_EffectiveFeed` / `…Ex` **不
//   受影响**（无机床句柄 ⇒ `0` 仍 = 不缩放）。
//
// **rev12 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W153（D-183 ① ② + 追加裁定 ②）：门面层兑现「取机床
//   默认」的缺省来源**——`XnSim_Run` / `XnSim_RunStations` **先**
//   解析出**最终进给倍率**（`opts->feedOverride > 0` ⇒ 用它；
//   **`<= 0` ⇒ 取机床默认倍率**，**无机床 ⇒ 1.0 ⇒ 不缩放且不
//   报错**；负数半边**已由 rev13 按 D-187 ① 订正**），再把它作为
//   **既有实参**传给时间轴。
//   **不给工时层追加机床参数**（ABI 冻结，D-153 ③）、**不新开
//   第二个入口** ⇒ 时间层 `XnSimTime_*` 的签名与语义**一字未改**。
//   **行为影响面**：机床默认倍率初值恒为 1.0 ⇒ 既有工时断言
//   **逐位不变**（因子 1.0 的乘法是**位精确**的）；只有在调用方
//   **显式**用 `XnMachine_SetOverride` 写入 ≠ 1.0 的机床默认倍率
//   时，回落才产生差异。
//
// **rev11 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W146：工位划分判据提到层内内部头**（**行为零变化**）——
//   ① 工位标记的判据（"哪条 Move 带 `XN_LINK_STATION`"）、工位
//   总数规则（`max(标记数, 1)`）与归属规则（"标记之前归第 0
//   工位"）抽到**层内内部头** `src/Sim/StationIndex.h` ⇒ 本文件
//   与工时侧 `src/Sim/Time.cpp`（新增 `XnSimTime_ComputeStations`）
//   **共用同一份实现** ⇒ 工位划分**不可能**分叉（抄两份必然分叉，
//   分叉后"门面的工位"与"工时的工位"不是同一个工位）。
//   ② 本文件原**唯一**读 `link` 枚举的助手 `sEnumRaw` 随之
//   **移除**（实现搬到内部头）⇒ **判据与错误码一字未动**；
//   ③ **零行为变化**：既有断言全绿。
//
// **rev10 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W134 / D-167：族内口径订正（两处行为变更）**——本波把
//   `XnSim_RunStations` 与**同族**入口（`XnSim_Run` /
//   `XnSim_CheckGougeEx` / `XnSim_CheckGougeStations`）的**两处口径
//   不一致**改正（此前的不一致由**派工单**造成，非实现笔误）：
//   ① **句柄悬空 ⇒ 原样传播 `XN_STALE_HANDLE`**：删除私有助手
//   `sStaleToBadParam`（**4 处**调用点：`mach` / `op` / 工序的
//   `tool` / 工位的 `tool`）⇒ 悬空**不再**被归一为
//   `XN_BAD_PARAM`。**跨分区仍是 `XN_WRONG_PARTITION`（一字未动）**
//   ——D-58 / D-69："**属别的分区**"与"**未登记**"是**两回事**
//   （两种病因）⇒ 归一会丢定位信息。**公共头 `Sim.h` 同步**：
//   `XnSim_RunStations` 的 `@retval` 把"句柄悬空"从
//   `XN_BAD_PARAM` 移出、**另列** `XN_STALE_HANDLE`（**零布局
//   变化**、零 ABI 破坏）。
//   （`XN_SIM_INPUT` / `XN_SIM_MEMORY`）：与 `XnSim_Run`
//   **同款** ⇒ 失败**细分原因可得**（此前**不写** ⇒ 细分原因
//   **不可得**）。⚠️ **写 `rep->fault` 不违反**失败契约：那条
//   纪律指的是**其它**出参（`out` / 命中缓冲 / `rep` 的**其它**
//   一部分**（已在文件头「说明」与「不变量」段写明，避免下一个
//   读代码的人误以为"失败路径一律不写"）。
//   **本波不改**：`sRunTimeline` / `sSegmentLength` / `sArcLength`
//   / `sEffectiveFeed` / `sCountStations` / `sPrepareStations` /
//   `sJudgeStations` / `sRunGougeStock` **一字未动**；旧入口
//   `XnSim_Run` / `XnSim_CheckGouge*` **一个字节未改** ⇒
//   **其余行为逐条不变**（既有断言全绿）。**另加 R1~R7 回归
//   护栏**（**只加测试、零行为变更**；W130 的只读差分实测结论
//   的可执行化）。
//
// **rev9 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W131：订正文件头缺口 ③ 的过期注记**（D-166 ② 裁②；**纯
//   注记、零 ABI、零行为变化**）：原文称「**工时模块尚未落地**」
//   ——**整段过期**：`src/Sim/Time.cpp` **早已实现**
//   ABI 基线**（`docs/ABI/XN_0.2.0-abi.txt`）里 ⇒ 改写为「**已
//   落地**」的表述，并**保留其仍然有效的待裁部分**：统一方向**已
//   定**为「以公共 `XnSimTime_Compute` 为**唯一权威**」（D-166 ②
//   裁①-a），但统一**属破坏性/行为变更批**（**A** `ARC_MORPH` 的
//   `nSpeedCapped` 会变既有数值 / **B** 须**新结构体 + 新入口**补
//   换刀与定向旋钮（**不能追加 `XnSimOpts`**：精确 `structSize`
//   + D-153 ③）/ **C** 非有限入参口径**相反** ⇒ 选公共端须改
//   `Sim.h` 的 `@retval`）⇒ **归下一版本**执行（D-166 ② 裁①-b）。
//   另补记 W130 的**只读差分实测**结论：门面私有 `sRunTimeline`
//   与公共 `XnSimTime_Compute` **不是两套算法，而是"一个算法 +
//   两套输入面"**（同输入 **8/11** 组 `cutTimeSec` / `totalTimeSec`
//   **逐位相同**，Δ 恒为 `+0.000000000000e+00 s`）；差值**全部**
//   来自**旋钮面**（快移倍率 / 换刀时长 / 定向时长 / 钻孔口径 /
//   `ARC_MORPH` 的 `nSpeedCapped` 计数 / 非有限入参口径）⇒ **不是**
//   算法不同。**本波不改任何代码**（不改工时算法、不改
//   `sRunTimeline`、不动 `Time.cpp`）。
//
// **rev8 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W131：追加"门面级"的多工位入口**（D-153 ③ 的追加式纪律：
//   **新请求结构体 + 新入口**；既有结构体**一个字段未加** ⇒ 零
//   布局变化、零 ABI 破坏）：`XnSimStationsReq`（**请求结构体
//   打包**——参数 > 5 ⇒ 用结构体，同 `XnRemoveRequest` 先例）
//   + `XnSim_RunStations`（门面按**每工位**的毛坯包络与刃径判
//   ⇒ W112-A / D-156 ① 的"**全检语义**"在**门面级****可兑现**
//   ——此前门面 `XnSim_Run` 只收**一份**包络 + 工序的**一把**刀
//   ⇒ 多工位下**永远不置位**）。**复用** W123 的三个内部件
//   **逐位一致**。**旧入口 `XnSim_Run` 一个字节未改**（仍是
//   "一份包络 / 一把刀"的单工位用法）⇒ 单工位时新旧入口
//   **逐字段一致**。**两遍结构**：**预检遍零写入**（参数 +
//   逐工位输入 + 刀路可取性 + 标记计数 + 工时 + 体素规模）⇒
//   失败时 `out` / `rep` / 命中缓冲**逐字节未改写**；**判定遍
//   不再失败** ⇒ 无半写。**工时与材料仍按整条刀路算一次**
//   （逐工位工时/材料属**另一波**，见 23 篇 D-164 ⇒ 不触发
//   W128 的"切片式分段首条长度恒 0 ⇒ 工时少算"陷阱）。
//
// **rev7 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W123：追加"逐工位"过切校核**（D-153 ③ 的追加式纪律：
//   **新结构体 + 新入口**；`XnSimReport` / `XnSimHit` /
//   `XnSimOpts` / `XnStockModel` **一个字段未加** ⇒ 零布局变化）：
//   ① `XnGougeStation`（**每工位一份**毛坯模型 + 刀具）/
//   `XnGougeStationResult`（**每工位一条**：已判 / 命中数 / 最大
//   深度）；② `XnSim_CheckGougeStations`（**逐工位**用**各自的**
//   包络与刃径判）⇒ W112-A 收紧的"**全检语义**"**首次可兑现**。
//   **旧入口 `XnSim_CheckGougeEx` 一个字节未改**（含其共用内核
//   `sRunGougeStock` **一字未动** ⇒ 旧入口行为**逐字段不变**）。
//   实现要点：工位上下文走**临时 Arena**（分配失败**如实报**
//   `XN_OOM`）⇒ 无"魔法上限"；工位按**索引升序**遍历、命中按
//   **Move 序号升序**产出（P6 逐位可复现）；**两遍扫描零半写**
//   （预检遍**一个字节都不写** ⇒ 失败路径 `rep` / `hits` / `out`
//   **逐字节未改写**）；**不自动修正**（缺包络/缺刀的工位**不判**、
//   **不借用**邻工位的包络）。
//
// **rev1 / 2026-10-20** —— **无残补**：本条的全部事实**已在本文件别处逐字有正本**（盒式头「说明」段 / 正文注释）⇒ 此处**不重复**。
//
// **rev2 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **接通三个"写而不读"的选项**（D-50 派工）：`voxel`
//   变成残料/干涉判定的真实分辨率（网格规模核算 + 分辨率过高
//   ⇒ `XN_SIM_MEMORY`）、`checkHolder` 决定刀柄/主轴头检查是否
//   在请求集内（影响 `nSkipped` 的披露口径）、`parallel` 在无
//   并行档时**显式拒绝**（不留假开关）。
//
// **rev3 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **D-63 补落地 / D-91**：`voxel` 的**用户单位由 mm 改为
//   µm**（`int32_t` 不变 ⇒ 零 ABI）；转换点唯一，在
//   `sResolveVoxel` 的用户值分支；自动派生路径逐位不变
//
// **rev4 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   `opts->feedOverride` 的逐字段 `isfinite` 守卫 ⇒ 非有限
//   ⇒ `XN_BAD_PARAM`（置于任何落笔之前，`rep` 逐字节未改写，
//   实测）；**只判非有限**（`0` = 用机床默认、负值 = 不缩放，
//   皆合法）。既有判据与错误码**一字不动**（D-102 ①）。
//
// **rev5 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W99（D-145）：过切校核"高度场可判"两类落地**——
//   新增 `XnSim_CheckGougeEx`（残料模型 + 刀具 ⇒ 毛坯包络
//   与刃径 ⇒ **纯算术、不需 XK**）：① 刀刃包络越出毛坯 XY
//   包络；② 刀尖穿出毛坯底面。**旧入口 `XnSim_CheckGouge`
//   一个字节未改**（仍是诚实桩）。`XnSim_Run` **接入同一
//   内核**（刀具**从工序上下文**取 ⇒ 不另造一套）⇒ 覆盖位
//   `XN_CLASHCOV_GOUGE_STOCK` 在"确实判过"时置位（D-18）；
//   "刀刃是否越出**工件成品面**"那一类**仍不判定**（需 XK
//   的 B-Rep 包含判定）⇒ **无对应覆盖位**。
//
// **rev6 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **W112-A：多工位刀路的"全检语义"披露**——过切校核
//   （`XnSim_CheckGougeEx` 与 `XnSim_Run` **共用同一内核**）
//   此前在**多工位**刀路上**照常置位**
//   `XN_CLASHCOV_GOUGE_STOCK` ⇒ 调用方读成"**已检且干净**"
//   ⇒ **漏报**（过切侧，D-98）。现：① **L9 自己数** IR 里的
//   `XnIkMoveSolve.station`——仿真不必然先跑 IK；工位号口径
//   **与 L8 一致**：标记之前 = −1、标记本身及其后 = 该工位号，
//   0 起 ⇒ n 个标记 = n 个工位）；② 多工位（≥1 个标记）⇒
//   覆盖位**按"全检语义"保持未置位**（本波只有**一份**包络/
//   **一把**刀 ⇒ 无法保证逐工位判定）；③ `nSkipped` **+1**
//   （能力缺失：缺每工位的包络与刃径；计数是**项**不是工位数
//   ⇒ 只 +1；**归因不可得**）；④ **命中照常产出**（保守方向
//   D-98：宁可多报不可漏报）。**单工位（零标记）路径逐字节
//   不变**（覆盖位 / `nSkipped` / 命中集合 / 错误码全部与
//   改动前相同）。**不自动修正**：不借用邻工位的包络、不把
//   多工位合并成一份悄悄判完（那会**谎报**全检）。

namespace {

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷**对象
// 表示**（字节），不做枚举转换 ⇒ 对越界值安全；形参取 **const 引用** ⇒ 不在
// 调用点触发 lvalue-to-rvalue 转换（与 `src/Motion/Toolpath.cpp`、
// `src/Post/Post.cpp` 的同款纪律）。
//
// ⚠️ **W146：本实现已搬到层内内部头** `src/Sim/StationIndex.h`
// （`xn_sim_station::EnumRaw`）⇒ 本文件与工时侧 `src/Sim/Time.cpp` 的
// **工位标记判据共用同一份实现**（本文件原先只有这一处读 `link` 枚举 ⇒
// 判据**不可能**分叉）。此处**不再**保留副本。

// ── 常量（`kTwoPi` / `kRadToDeg` / `kDegToRad` **已搬到**层内内部头
// `src/Sim/SegmentLength.h`——它们**只**服务于段长 / 弧长算法 ⇒ 随算法同迁）────
constexpr double kPi = 3.14159265358979323846;       ///< 圆周率
constexpr double kLenEps = 1.0e-9;                    ///< 段长判零容差（mm）
constexpr double kTimeEps = 1.0e-12;                  ///< 时间判零容差（s）

/// 仿真时间轴与统计（**内部形态**；不进入公共 ABI）。
typedef struct XnSimTimeline {
    int32_t nMoves;        ///< 参与统计的 Move 数
    int32_t nCutMoves;     ///< 切削 Move 数（含 LEAD_IN / LEAD_OUT / DRILL）
    int32_t nRapidMoves;   ///< 快移 Move 数
    int32_t nDrillMoves;   ///< 钻孔 Move 数
    int32_t nLeadMoves;    ///< 进刀 / 退刀 Move 数
    int32_t nDwellMoves;   ///< 停留 Move 数
    int32_t nMorphMoves;   ///< 刀轴渐变 Move 数
    int32_t nToolChanges;  ///< 换刀次数
    int32_t nSpeedCapped;  ///< 因主轴转速封顶导致进给下调的 Move 数
    int32_t nSettleEvents; ///< 定位稳定事件数
    double  cutLength;     ///< 切削总长（mm）
    double  rapidLength;   ///< 快移总长（mm）
    double  cutTimeSec;    ///< 切削工时（s）
    double  rapidTimeSec;  ///< 快移工时（s）
    double  settleTimeSec; ///< 定位稳定工时（s）
    double  totalTimeSec;  ///< 总工时（s）
    double  spindleRevs;   ///< 主轴转数（rev）
} XnSimTimeline;

// ── 该 Move 是否参与切削（**口径已收敛为一份**）────────────────────────────
//
// ⚠️ **W173：本地实现已删除** ⇒ 本文件的切削类判定改用层内内部头
// `src/Sim/CutKind.h` 的 `xn_sim_cut::IsCutKind`（**唯一**实现）⇒ 门面、公共工时层
// （`src/Sim/Time.cpp`）与材料层（`src/Sim/Material.cpp`）**三处共用一份** ⇒
// **分叉不可能**再发生（同款机制：`src/Sim/SegmentLength.h` / W167）。
//
// **判据一字未改**（白名单）：`FEED` / `ARC` / `HELIX` / `TROCHOID` / `LEAD_IN` /
// `LEAD_OUT` / `DRILL` ⇒ 切削类；其余 ⇒ 非切削类。
// ⚠️ **`XN_MOVE_ARC_MORPH` 刻意排除**（只动 axis 不动 pt ⇒ **不参与材料去除**）——
// W168（D-197 ③）已裁定以公共端 `XnSimTime_Compute` 为**唯一权威**，门面的旧
// 「排除法」（≠ 快移 且 ≠ 停留）已随之改为**白名单**；本波**不**再改动该口径。
//
// **与公共契约面的关系**：公共头 `XN/Sim/Time.h` 的 `nCutMoves` 明写**含**
// `LEAD_IN` / `LEAD_OUT` / `DRILL` ⇒ 本判据与该契约**逐项一致**（`ARC_MORPH`
// 不在其列）。**与公共端的关系**：三处**同一份**判据 ⇒ "门面的工时"与"工时的
// 工时"**必然**一致；唯 `DRILL` 的**有效**切削归类在公共端另受 `countDrillAsCut`
// 开关控制（默认 1 ⇒ 默认配置下**两侧同款**）——那是**调用方选项**，不是判据分叉。
//
// ★ **"非切削" ≠ "快移"**（不变）：本判据判成非切削的 Move **不**落进快移分支
// （`sRunTimeline` 的快移分支判的是 `mv->kind == XN_MOVE_RAPID`）⇒ `DWELL` /
// `ARC_MORPH` 归"**其它**"（既不切削、也不快移、也不计工时）⇒ 与公共端**逐类相同**。

// ── 实际进给反算（恒线速封顶后的真实值；`capped` ⟺ 因封顶降速）────────────
//
// 公式与 `Sim/Time.h` 的 `XnSimTime_EffectiveFeed` 同源。**差异一处并登记**：
// 本实现把 `capped` 限定为"**因主轴转速封顶**而降速"，而 `Time.h` 的字面写法是
// "进给倍率作用后仍小于名义值即置位"。本实现取前者，因门面的 `nSpeedCapped`
// 字段语义就是"因主轴转速封顶导致进给被下调"（`Sim.h`）。
double sEffectiveFeed(const XnMove* mv, double toolDia, double spindleRpmMax,
                      double feedOverride, int32_t* capped)
{
    if (capped != nullptr) {
        *capped = 0;
    }
    double feed = mv->feed;
    if (feed <= 0.0) {
        return 0.0;
    }
    if (xn_sim_station::EnumRaw(mv->speedMode) == XN_SPEED_SURFACE) {   // **按位取值**
        double cap = 0.0;
        if (mv->rpmMax > 0.0) {
            cap = mv->rpmMax;
        }
        if (spindleRpmMax > 0.0 && (cap <= 0.0 || spindleRpmMax < cap)) {
            cap = spindleRpmMax;
        }
        double n = mv->rpm;
        if (cap > 0.0 && n > cap) {
            n = cap;
        }
        if (n > 0.0 && toolDia > 0.0) {
            const double fRpm = kPi * toolDia * n / 1000.0;  // mm/min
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

// ── 门面级进给倍率解析（D-183 ① ② + 追加裁定 ② + D-187 ① 订正）─────────────
//
// **层级职责**：机床默认倍率的回落**只发生在门面**（`XnSim_Run` /
// `XnSim_RunStations`）——它们**有**机床句柄 ⇒ 门面**先**解析出**最终因子**，
// 再把它作为**既有实参**（`sRunTimeline` 的 `feedOverride` 形参）传给工时层。
// **不给工时层追加机床参数**（ABI 冻结，D-153 ③），**不新开第二个入口**。
//
// **解析规则（与工时层既有归一逐字同款）**：
//   · `optsValue > 0`  ⇒ 用该**显式因子**；
//   · `optsValue <= 0` ⇒ 取**机床默认倍率**（`machDefault`）；**无机床 / 无有效
//     默认 ⇒ 1.0** ⇒ 不缩放，**不得报错**（兑现 `Sim/Sim.h` 的 "0 = 用机床默认"
//     承诺）。
//
// ⚠️ **D-187 ①（订正：删去负数特例）**：此前本解析器把**负数**单列为"不缩放"
// （沿用 D-89 ③ 的负数半边）⇒ 与工时层（`src/Sim/Time.cpp`：`feedOverride <= 0
// ⇒ 取机床值 ⇒ 否则 1.0`）**分叉**。经核实：D-89 ③ 的语境是**没有机床默认可
// 回落**的**旧纯函数入口**（`XnSimTime_EffectiveFeed` / `…Ex`）⇒ 那里**没有**机床
// 可回落 ⇒ 负数只能"不缩放"；而门面**有**机床默认 ⇒ **负数与 0 同义**（都取机床
// 默认）⇒ 本解析器**删去**负数特例，改为 `<= 0 ⇒ 取机床默认` ⇒ **两条路径逐位
// 同款，不再分叉**。
// ⚠️ **纯函数族不受影响**：`XnSimTime_EffectiveFeed` / `…Ex` **无机床句柄** ⇒ 其
// 倍率实参 `0` = **不缩放**（`Sim/Time.h` 的既有注释，**不改**）。
//
// ⚠️ **非有限不会走到这里**：门面入口**已**拒绝 `opts->feedOverride` 非有限
// （`XN_BAD_PARAM`，见 `XnSim_Run` / `XnSim_RunStations` 的入口守卫）⇒ 本助手
// **不会**收到 NaN / ±Inf；机床默认只可能经 `XnMachine_SetOverride` 写入
// （**恒有限且 > 0**）⇒ `machDefault` 非法 ⇒ 按"无有效机床默认"处理（1.0）。
double sResolveFeedOverride(double optsValue, double machDefault)
{
    if (optsValue > 0.0) {
        return optsValue;                           // 显式因子
    }
    // <= 0 ⇒ 取机床默认（**与工时层既有归一逐字同款**）
    if (machDefault > 0.0 && std::isfinite(machDefault)) {
        return machDefault;
    }
    return 1.0;                                     // 无机床 / 无有效默认 = 不缩放
}

// ── 快移速率：机床 `limit.rapidMax` 的**各线性轴最小值**（保守取值）────────
//
// 无机床（或机床无有效快移限位）时返回 0 —— 调用方据此判定"快移工时不可算"，
// **不用任何假定的快移速度糊一个数出来**。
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

// ── 时间轴推进：逐 Move 事件派发 + 统计汇总（遍历按序号升序）────────────────
//
// `toolDia` <= 0：无刀具信息（恒线速段按名义进给处理）。
// `rapidRate` <= 0：快移速率不可得 ⇒ 快移工时不可算（本实现记 0 并登记）。
// `settleSec` <= 0：机床无定位稳定时间 ⇒ 不计定位稳定事件。
XnStatus sRunTimeline(const XnToolpath* tp, double toolDia, double spindleRpmMax,
                      double rapidRate, double settleSec, double feedOverride,
                      XnSimTimeline* out)
{
    if (tp == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnSimTimeline tl;
    tl.nMoves = 0;
    tl.nCutMoves = 0;
    tl.nRapidMoves = 0;
    tl.nDrillMoves = 0;
    tl.nLeadMoves = 0;
    tl.nDwellMoves = 0;
    tl.nMorphMoves = 0;
    tl.nToolChanges = 0;
    tl.nSpeedCapped = 0;
    tl.nSettleEvents = 0;
    tl.cutLength = 0.0;
    tl.rapidLength = 0.0;
    tl.cutTimeSec = 0.0;
    tl.rapidTimeSec = 0.0;
    tl.settleTimeSec = 0.0;
    tl.totalTimeSec = 0.0;
    tl.spindleRevs = 0.0;

    const int32_t n = XnToolpath_Count(tp);
    tl.nMoves = n;
    const XnMove* prev = nullptr;
    int32_t prevTool = 0;

    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus st = XnToolpath_At(tp, i, &mv);
        if (st != XN_OK || mv == nullptr) {
            return st != XN_OK ? st : XN_BAD_PARAM;
        }
        const double len = xn_sim_segment::SegmentLength(prev, mv);

        switch (xn_sim_station::EnumRaw(mv->kind)) {   // **按位取值**（不读枚举值）
        case XN_MOVE_RAPID:
            tl.nRapidMoves += 1;
            tl.rapidLength += len;
            break;
        case XN_MOVE_DWELL:
            tl.nDwellMoves += 1;
            break;
        case XN_MOVE_LEAD_IN:
        case XN_MOVE_LEAD_OUT:
            tl.nLeadMoves += 1;
            tl.nCutMoves += 1;
            tl.cutLength += len;
            break;
        case XN_MOVE_DRILL:
            tl.nDrillMoves += 1;
            tl.nCutMoves += 1;
            tl.cutLength += len;
            break;
        case XN_MOVE_ARC_MORPH:
            tl.nMorphMoves += 1;
            break;
        default:
            tl.nCutMoves += 1;
            tl.cutLength += len;
            break;
        }

        // ── 工时累加 ────────────────────────────────────────────────────────
        double segTime = 0.0;
        if (xn_sim_cut::IsCutKind(mv->kind)) {
            int32_t capped = 0;
            const double feed = sEffectiveFeed(mv, toolDia, spindleRpmMax,
                                               feedOverride, &capped);
            if (capped != 0) {
                tl.nSpeedCapped += 1;
            }
            if (feed > kTimeEps && len > kLenEps) {
                segTime = len / feed * 60.0;  // mm / (mm/min) → min → s
                tl.cutTimeSec += segTime;
                if (mv->rpm > 0.0) {
                    tl.spindleRevs += mv->rpm / 60.0 * segTime;
                }
            }
        } else if (xn_sim_station::EnumRaw(mv->kind) == XN_MOVE_RAPID) {   // **按位取值**
            if (rapidRate > kTimeEps && len > kLenEps) {
                segTime = len / rapidRate * 60.0;
                tl.rapidTimeSec += segTime;
            }
        }

        // ── 定位稳定事件（快移后 / 进退刀后各计一次；换刀后不计）────────────
        if (settleSec > 0.0) {
            if (xn_sim_station::EnumRaw(mv->kind) == XN_MOVE_RAPID ||   // **按位取值**
                xn_sim_station::EnumRaw(mv->kind) == XN_MOVE_LEAD_IN ||
                xn_sim_station::EnumRaw(mv->kind) == XN_MOVE_LEAD_OUT) {
                tl.nSettleEvents += 1;
                tl.settleTimeSec += settleSec;
            }
        }

        // ── 换刀事件（刀号变化即换刀；刀号 0 = 不换刀）────────────────────
        if (mv->tool != 0 && mv->tool != prevTool) {
            tl.nToolChanges += 1;
        }
        if (mv->tool != 0) {
            prevTool = mv->tool;
        }
        prev = mv;
    }

    tl.totalTimeSec = tl.cutTimeSec + tl.rapidTimeSec + tl.settleTimeSec;
    *out = tl;
    return XN_OK;
}

// ── 门面私有：命中缓冲的自洽性校验（容量与缓冲必须同时给出）────────────────
XnStatus sCheckHitsBuffer(const XnSimOpts* opts)
{
    if (opts == nullptr) {
        return XN_OK;
    }
    if (opts->capHits < 0) {
        return XN_BAD_PARAM;
    }
    if (opts->hits == nullptr && opts->capHits > 0) {
        return XN_BAD_PARAM;  // 容量非零却无缓冲：自相矛盾
    }
    if (opts->hits != nullptr && opts->capHits <= 0) {
        return XN_BAD_PARAM;  // 有缓冲却无容量：截断语义无法判定
    }
    return XN_OK;
}

// ── 体素分辨率（`XnSimOpts.voxel`）的常量与网格规模核算 ───────────────────
//
// **体素边长是残料/干涉判定的分辨率**：网格越细，能分辨的过切越浅，
// 但格数按三次方增长 ⇒ 分辨率过高就是内存不足。`XN_SIM_MEMORY` 的分类语义
// 原文就是"内存不足（体素分辨率过高）"——本门面据此把分辨率与内存直接挂钩。
//
// **单位分工**：用户值是 **µm**（D-63 / D-91），本块常量与格数核算是 **mm**
// （内部量纲）⇒ 换算点唯一，在 `sResolveVoxel` 的用户值分支。
constexpr int32_t kVoxelCellsPerAxis = 256;   ///< 自动派生时每轴的格数上限
constexpr int64_t kVoxelCellsMax = 67108864;   ///< 网格总格数上限（64 Mi 格）
constexpr double kVoxelMinMm = 1.0e-4;         ///< 体素边长下界（mm；更细无意义）

// ── 刀路扫掠包围盒（**网格规模的下界**；残料模型不可得时用之）──────────────
//
// **不是模型**：残料模型不可得时，本门面用它核算"网格至少得有多大"，
// 并在文件头登记（不冒充模型、不拿它当毛坯尺寸）。
XnStatus sToolpathExtent(const XnToolpath* tp, XnVec3* bbMin, XnVec3* bbMax)
{
    if (tp == nullptr || bbMin == nullptr || bbMax == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(tp);
    if (n <= 0) {
        return XN_SIM_INPUT;               // 空刀路：失败原因出参
    }
    bool first = true;
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus st = XnToolpath_At(tp, i, &mv);
        if (st != XN_OK || mv == nullptr) {
            return (st != XN_OK) ? st : XN_BAD_PARAM;
        }
        if (first) {
            *bbMin = mv->pt;
            *bbMax = mv->pt;
            first = false;
            continue;
        }
        if (mv->pt.x < bbMin->x) { bbMin->x = mv->pt.x; }
        if (mv->pt.y < bbMin->y) { bbMin->y = mv->pt.y; }
        if (mv->pt.z < bbMin->z) { bbMin->z = mv->pt.z; }
        if (mv->pt.x > bbMax->x) { bbMax->x = mv->pt.x; }
        if (mv->pt.y > bbMax->y) { bbMax->y = mv->pt.y; }
        if (mv->pt.z > bbMax->z) { bbMax->z = mv->pt.z; }
    }
    return XN_OK;
}

// ── 网格格数：各轴 ceil(边长 / 体素) 的乘积（各轴至少 1 格）────────────────
//
// **溢出保护**：任一轴的格数已超上限时**直接返回超限值**，不做乘法
// （避免 int64 溢出后反而变小）。
int64_t sGridCells(const XnVec3& bbMin, const XnVec3& bbMax, double voxel)
{
    const double ex = bbMax.x - bbMin.x;
    const double ey = bbMax.y - bbMin.y;
    const double ez = bbMax.z - bbMin.z;
    double axes[3] = { ex, ey, ez };
    int64_t n[3] = { 1, 1, 1 };
    for (int32_t k = 0; k < 3; ++k) {
        if (!(axes[k] > 0.0)) {
            continue;                       // 该轴退化：按 1 格计
        }
        const double cells = ceil(axes[k] / voxel);
        if (!isfinite(cells) || cells > static_cast<double>(kVoxelCellsMax)) {
            return kVoxelCellsMax + 1;       // 明显超限：不做乘法
        }
        n[k] = static_cast<int64_t>(cells);
        if (n[k] < 1) {
            n[k] = 1;
        }
    }
    return n[0] * n[1] * n[2];
}

// ── 体素分辨率的解析：用户值优先，0 = 按模型自动派生 ───────────────────────
//
// **两套单位，转换点唯一**：用户值（`XnSimOpts.voxel`）的单位是 **µm**
// （D-63 裁决 / D-91 补落地），而本文件的**内部量纲一律是 mm**（包围盒边长、
// `kVoxelMinMm`、格数核算都是 mm）⇒ 用户值分支在此**做一次 µm → mm 换算**，
// 其余代码**只见 mm**。
//
// 自动派生规则：按**模型**（残料包围盒；不可得时用刀路扫掠包围盒）的最长边，
// 使每轴格数不超过 `kVoxelCellsPerAxis`；并以下界 `kVoxelMinMm` 兜底。
// @return 解析出的体素边长（**mm**，> 0）；0 = **分辨率不可解**（范围不可得）。
double sResolveVoxel(const XnSimOpts* opts, const XnVec3& bbMin, const XnVec3& bbMax)
{
    if (opts != nullptr && opts->voxel > 0) {
        // **µm → mm**（D-63：用户值单位是 µm）。`int32_t` 不变 ⇒ 零 ABI。
        // 换算只发生在此**一处** ⇒ 内部量纲（mm）不受影响，自动派生路径逐位不变。
        return static_cast<double>(opts->voxel) * 1.0e-3;
    }
    const double ex = bbMax.x - bbMin.x;
    const double ey = bbMax.y - bbMin.y;
    const double ez = bbMax.z - bbMin.z;
    double longest = ex;
    if (ey > longest) { longest = ey; }
    if (ez > longest) { longest = ez; }
    if (!(longest > 0.0)) {
        return 0.0;                         // 范围不可得：分辨率不可解
    }
    const double auto_ = longest / static_cast<double>(kVoxelCellsPerAxis);
    return (auto_ > kVoxelMinMm) ? auto_ : kVoxelMinMm;
}

// ── 门面私有：报告的零值初始化（成功路径一次性写全，杜绝半写）──────────────
void sInitReport(XnSimReport* rep)
{
    rep->fault = XN_SIM_OK;
    rep->nHits = 0;
    rep->nGouge = 0;
    rep->nClash = 0;
    rep->maxGouge = 0.0;
    rep->cutTimeSec = 0.0;
    rep->totalTimeSec = 0.0;
    rep->removedVol = 0.0;
    rep->stockLeft = 0.0;
    rep->toolLifePct = 0.0;
    rep->coverage = 0;       // 覆盖位：**未执行的检查不置位**（D-18）
    rep->nSkipped = 0;
    rep->nAirMoves = 0;
    rep->airTimeSec = 0.0;
    rep->nSpeedCapped = 0;
}

// ═══════════════════════════════════════════════════════════════════════════
// 过切内核（D-145）："高度场可判"的两类——毛坯包络 + 刃径 ⇒ **纯算术、不需 XK**
// ═══════════════════════════════════════════════════════════════════════════

/// 过切内核的产物（**内部形态**；不进入公共 ABI）。
typedef struct XnGougeOutcome {
    int32_t nTotal;    ///< 命中总数（**不因容量截断**）
    int32_t nWritten;  ///< 实际写入条数
    double  maxDepth;  ///< 最大越界深度（mm；**只覆盖已写入**的条目）
    int32_t truncated; ///< 非 0 = 命中数超出容量（截断）
    int32_t nStation;  ///< 刀路里的**工位数**（`XN_LINK_STATION` 标记数；0 = 单工位）
} XnGougeOutcome;

/// 该 Move 是否参与过切判定（"**真正吃材料**"的 kind）。
///
/// **判**（切削类）：`FEED` / `ARC` / `HELIX` / `TROCHOID` / `DRILL`。
/// **不判**（非切削 / 过渡类）：`RAPID`（快移）/ `DWELL`（停留）/
/// `LEAD_IN` / `LEAD_OUT`（进退刀）/ `ARC_MORPH`（刀轴渐变，**只动 axis 不动
/// pt**）——快移、停留、进退刀**不判**（D-145 的口径：只对真正吃材料的 Move
/// 判过切；快移越过毛坯不构成"切坏毛坯"）。
///
/// @param kind Move 类型（**按位取值**判 ⇒ 对越界值安全）
/// @return 非 0 = 该 Move 参与过切判定
///
/// @note **枚举读取口径（D-109 ③）**：`kind` 是**公共结构体 `XnMove` 的字段** ⇒
///       宿主**可以**构造 ⇒ 属**引擎外**的值 ⇒ 越界值**一读即 UB** ⇒ "先读再判"
///       的守卫**自身**成了缺陷。形参取 **const 引用** ⇒ 调用点**不触发**
///       lvalue-to-rvalue 转换；体内**按位取值**（`xn_sim_station::EnumRaw`）⇒
///       **case 集合与返回值一字未改**（越界值走 `default` ⇒ 非切削类 ⇒ 改前是
///       UB 下的"通常结果"、改后是**定义良好的**⇒ **移除 UB 面，不是新增行为**）。
bool sIsGougeJudged(const XnMoveKind& kind)
{
    switch (xn_sim_station::EnumRaw(kind)) {   // **按位取值**（不读枚举值）
    case XN_MOVE_FEED:
    case XN_MOVE_ARC:
    case XN_MOVE_HELIX:
    case XN_MOVE_TROCHOID:
    case XN_MOVE_DRILL:
        return true;
    default:
        return false;
    }
}

/// 三分量是否全有限（**第三类浮点入参**守卫；D-94 / D-98）。
///
/// @param v 三维向量
/// @return 非 0 = 全有限
bool sVec3Finite(const XnVec3& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

/// 越界判定：刀刃包络越出毛坯 XY 包络 / 刀尖穿出毛坯底面。
///
/// **判据（与 `Sim.h` rev3 的头注一一对应）**：
///   ① **刀刃包络** = 以刀尖为中心、半径 `r = 刃径/2` 的圆盘（在 XY 平面上的
///      投影）；**越出毛坯 XY 包络** ⇔
///      `pt.x - r < bbMin.x` ∨ `pt.x + r > bbMax.x` ∨
///      `pt.y - r < bbMin.y` ∨ `pt.y + r > bbMax.y`；
///   ② **刀尖穿出毛坯底面** ⇔ `pt.z < bbMin.z`。
///
/// **比较方向**：一律**严格不等号** ⇒ **贴边不算越界**（`pt.x + r == bbMax.x`
/// **不**命中）——刀刃恰好落在毛坯边界上是**正常加工状态**，不是过切。
///
/// **越界深度（mm，**非负**）**：① 取四侧越界量（刀刃包络超出该侧面的量）的
/// **最大者**；② = `bbMin.z - pt.z`。两类同时成立时取**更深**者（相等时取 ①
/// ⇒ 顺序固定 ⇒ **确定性**）。
///
/// **命中位置**（工件系，mm）：① = 刀刃包络在该越界方向上的**极值点**（落在
/// 圆周上，即真正越界的那点刃口）；② = 刀尖本身。
///
/// @param pt    刀尖（工件系，mm）
/// @param r     刀刃包络半径（mm；> 0）
/// @param bbMin 毛坯包围盒最小角（工件系，mm）
/// @param bbMax 毛坯包围盒最大角（工件系，mm）
/// @param out   接收命中位置与深度（**仅在返回非 0 时被写**）
/// @return 非 0 = 该 Move 越界（过切）
bool sJudgeGouge(const XnVec3& pt, double r, const XnVec3& bbMin, const XnVec3& bbMax,
                 XnSimHit* out)
{
    // 四侧越界量（> 0 才算越界 ⇒ 贴边不算）
    const double over[4] = {
        bbMin.x - (pt.x - r),   // −X 侧
        (pt.x + r) - bbMax.x,   // +X 侧
        bbMin.y - (pt.y - r),   // −Y 侧
        (pt.y + r) - bbMax.y    // +Y 侧
    };
    int32_t side = -1;
    double best = 0.0;
    for (int32_t k = 0; k < 4; ++k) {
        if (over[k] > best) {   // 严格大于 ⇒ 并列时取**先出现**者（确定性）
            best = over[k];
            side = k;
        }
    }
    const double below = bbMin.z - pt.z;   // > 0 ⇒ 刀尖穿出毛坯底面
    if (side < 0 && !(below > 0.0)) {
        return false;                        // 未越界（**贴边也不算**）
    }
    if (side < 0) {
        // **只有**底面穿出（无 XY 侧越界）⇒ 命中位置 = 刀尖（穿出点）
        out->pt = pt;
        out->depth = below;
        return true;
    }
    if (below > best) {
        // 底面穿出更深 ⇒ 命中位置 = 刀尖（穿出点）
        out->pt = pt;
        out->depth = below;
        return true;
    }
    XnVec3 hitPt = pt;
    if (side == 0) {
        hitPt.x = pt.x - r;
    } else if (side == 1) {
        hitPt.x = pt.x + r;
    } else if (side == 2) {
        hitPt.y = pt.y - r;
    } else {
        hitPt.y = pt.y + r;
    }
    out->pt = hitPt;
    out->depth = best;
    return true;
}

/// 过切内核（"高度场可判"两类；毛坯包络 + 刃径 ⇒ 纯算术、**不需 XK**）。
///
/// **两遍扫描**（保证"**失败路径不改写调用方出参**"）：
///   ① **预检遍**：Move 可取 + **切削类** Move 的刀尖坐标有限（**不读不判**：
///      非切削类 Move 的坐标本入口**不读** ⇒ 不判）+ **工位标记计数**
///      （**只读不写**：计数落在局部变量里 ⇒ 预检遍仍**一个字节都不写**）；
///   ② **判定遍**：逐 Move 判越界 ⇒ 写命中缓冲 + 计数（**此后不再失败**）。
///
/// **遍历按 Move 序号升序**（P6：结果与串行**逐位一致**）。
///
/// **工位自数**（W112-A）：本内核**自己数** IR 里的 `XN_LINK_STATION` 标记
/// （**不依赖** L8 的 `XnIkMoveSolve.station`——仿真**不必然**先跑 IK；先例：
/// L10 写出器同样自数）。**工位号口径与 L8 一致**（`include/XN/IK/PostXf.h`）：
/// **标记之前 = −1、标记本身及其后 = 该工位号（0 起）** ⇒ **n 个标记 = n 个
/// 工位**。计数只用于"**是否多工位**"这一个判据 ⇒ **n 个标记 ⇒ 多工位**。
/// 计数放在**预检遍**（与"Move 可取"同一遍）⇒ 判定遍**不再新增失败路径**
/// ⇒ **两遍扫描零半写**的结构不变。
///
/// @param tp      刀路（只读）
/// @param bbMin   毛坯包围盒最小角（工件系，mm）
/// @param bbMax   毛坯包围盒最大角（工件系，mm）
/// @param toolDia 刃径（mm；> 0 ⇒ 刀刃包络半径 = `toolDia/2`）
/// @param hitsBuf 命中缓冲（可空 = 只计数不落笔）
/// @param capHits 命中缓冲容量
/// @param out     接收产物
/// @return `XN_OK`；预检失败 ⇒ `XN_BAD_PARAM`（**此时尚未落笔**）
XnStatus sRunGougeStock(const XnToolpath* tp, const XnVec3& bbMin, const XnVec3& bbMax,
                        double toolDia, XnSimHit* hitsBuf, int32_t capHits,
                        XnGougeOutcome* out)
{
    if (tp == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(tp);
    // ── 预检遍（**不写任何东西**）─────────────────────────────────────────
    int32_t nStation = 0;   // 工位数（`XN_LINK_STATION` 标记数；W112-A）
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus st = XnToolpath_At(tp, i, &mv);
        if (st != XN_OK || mv == nullptr) {
            return (st != XN_OK) ? st : XN_BAD_PARAM;
        }
        /* **工位/换面标记计数**（D-149）：**按位取值**（D-109 ③）——`link` 是公共
           枚举、宿主**可以**构造越界值 ⇒ 直读枚举值**一读即 UB** ⇒ 按整数值判
           （与 `src/Post/Post.cpp` 的同款读法）。计数**按索引升序**遍历 ⇒ 与遍历
           顺序无关（P6 确定性）。*/
        if (xn_sim_station::IsStationMark(mv)) {
            ++nStation;
        }
        if (sIsGougeJudged(mv->kind) && !sVec3Finite(mv->pt)) {
            // 刀尖非有限 ⇒ 比较式判据**恒假** ⇒ **静默漏报**（D-98 的方向
            // 判据：漏报 = 过切）⇒ 显式报错（**不夹值、不静默跳过**）。
            // ⚠️ **纵深防御**：IR 写入门（`XnToolpath_Push`，D-64）已先拒
            // **非有限的 Move 浮点字段** ⇒ 经公共 API **不可达**本判据
            // （**未实测**：无法构造这样的刀路）⇒ 保留它只为"万一将来 IR 写
            // 入面放宽了，这层仍是硬的"。
            return XN_BAD_PARAM;
        }
    }
    // ── 判定遍（**此后不再失败** ⇒ 命中缓冲不会被半写）────────────────────
    const double r = toolDia * 0.5;
    XnGougeOutcome oc;
    oc.nTotal = 0;
    oc.nWritten = 0;
    oc.maxDepth = 0.0;
    oc.truncated = 0;
    oc.nStation = nStation;   // 工位数回传（W112-A：覆盖位的"全检语义"判据）
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(tp, i, &mv) != XN_OK || mv == nullptr) {
            continue;   // 预检已证可取 ⇒ **不可达**；此处不返回错误（避免半写）
        }
        if (!sIsGougeJudged(mv->kind)) {
            continue;   // 快移 / 停留 / 进退刀 / 刀轴渐变：**不判**
        }
        XnSimHit hit = {};
        if (!sJudgeGouge(mv->pt, r, bbMin, bbMax, &hit)) {
            continue;
        }
        hit.target = XN_SIM_STOCK;        // 命中对象：**毛坯**（越出毛坯边界）
        hit.kind = XN_HIT_CUTTING_EDGE;   // 命中部位：**切削刃口**
        hit.moveIndex = i;                // 可审计性：**逐条带 Move 序号**
        oc.nTotal += 1;
        if (oc.nWritten < capHits && hitsBuf != nullptr) {
            hitsBuf[oc.nWritten] = hit;
            oc.nWritten += 1;
            if (hit.depth > oc.maxDepth) {
                oc.maxDepth = hit.depth;  // 只覆盖**已写入**的条目（同 `Report.cpp`）
            }
        }
    }
    oc.truncated = (oc.nTotal > oc.nWritten) ? 1 : 0;
    *out = oc;
    return XN_OK;
}

// ═══════════════════════════════════════════════════════════════════════════
// 逐工位过切内核（W123）：**每工位一份**包络与刃径 ⇒ "全检语义"**可兑现**
// ═══════════════════════════════════════════════════════════════════════════
//
// **为什么另起一套内核**（不改 `sRunGougeStock`）：旧内核的判据**只有一份**包络与
// **一把**刀 ⇒ 多工位下**无法**保证各工位段都判过 ⇒ 覆盖位**恒不置位**（W112-A
// 的"全检语义"）⇒ **功能未兑现**。⇒ 新增**逐工位**内核：每个工位段用**它自己
// 的**毛坯包络与刃径判。**旧内核 `sRunGougeStock` 一个字节未动** ⇒ 旧入口
// `XnSim_CheckGougeEx` 的行为**逐字段不变**。

/// 逐工位的判定上下文（**内部形态**；不进入公共 ABI）。
struct XnGougeStationCtx {
    XnVec3 bbMin;      ///< 该工位的毛坯包围盒最小角（工件系，mm）
    XnVec3 bbMax;      ///< 该工位的毛坯包围盒最大角（工件系，mm）
    double  r;         ///< 该工位的刀刃包络半径（mm；= 刃径/2）
    double  maxGouge;  ///< 该工位**已写入**命中的最大深度（mm）
    int32_t judged;    ///< 1 = 该工位有真实包络与刃径（**已判**）
    int32_t nGouge;    ///< 该工位**已写入**的命中数
};

/// 逐工位内核的产物（**内部形态**；不进入公共 ABI）。
struct XnGougeStationsOutcome {
    int32_t nTotal;    ///< 命中总数（**不因容量截断**）
    int32_t nWritten;  ///< 实际写入条数
    double  maxDepth;  ///< 最大越界深度（mm；**只覆盖已写入**的条目）
    int32_t truncated; ///< 非 0 = 命中数超出容量（截断）
    int32_t nUnjudged; ///< 未判工位数（缺包络或缺刀）
};

/// 预检遍 ①：数工位（IR 里的 `XN_LINK_STATION` 标记数）+ 校验 Move 可取与坐标有限。
///
/// **不写任何东西**（计数落在局部变量里 ⇒ 预检遍**一个字节都不写** ⇒ 失败路径
/// 调用方出参**逐字节未改写**）。
///
/// @param tp     刀路（只读）
/// @param nMark  接收工位数（标记数）
/// @return `XN_OK`；Move 取不到 ⇒ 如实上报；**切削类** Move 的刀尖坐标非有限 ⇒
///         `XN_BAD_PARAM`（比较式判据遇非有限**恒假** ⇒ **静默漏报** ⇒ D-98 方向）
XnStatus sCountStations(const XnToolpath* tp, int32_t* nMark)
{
    if (tp == nullptr || nMark == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(tp);
    int32_t count = 0;   // 工位数（`XN_LINK_STATION` 标记数；**只读不写**）
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus st = XnToolpath_At(tp, i, &mv);
        if (st != XN_OK || mv == nullptr) {
            return (st != XN_OK) ? st : XN_BAD_PARAM;
        }
        /* **工位/换面标记计数**（D-149）：**按位取值**（D-109 ③）——`link` 是公共
           枚举、宿主**可以**构造越界值 ⇒ 直读枚举值**一读即 UB** ⇒ 按整数值判
           （与 `src/Post/Post.cpp` 的同款读法）。计数**按索引升序**遍历 ⇒ 与遍历
           顺序无关（P6 确定性）。*/
        if (xn_sim_station::IsStationMark(mv)) {
            ++count;
        }
        if (sIsGougeJudged(mv->kind) && !sVec3Finite(mv->pt)) {
            // 刀尖非有限 ⇒ 比较式判据**恒假** ⇒ **静默漏报**（D-98 的方向
            // 判据：漏报 = 过切）⇒ 显式报错（**不夹值、不静默跳过**）。
            // ⚠️ **纵深防御**：IR 写入门（`XnToolpath_Push`，D-64）已先拒
            // **非有限的 Move 浮点字段** ⇒ 经公共 API **不可达**本判据。
            return XN_BAD_PARAM;
        }
    }
    *nMark = count;
    return XN_OK;
}

/// 预检遍 ②：逐工位输入的**校验与取数**（**不写调用方出参**）。
///
/// **逐工位取数**（每工位**各自**的毛坯包络与刃径）⇒ 判定遍才能"各判各的"。
/// **缺资料不报错**：缺包络或缺刀 ⇒ 该工位 `judged = 0`（**不判**）⇒ 由调用遍
/// 计入 `nSkipped` 并让覆盖位**不置位**（D-18：覆盖位被置位 ⟺ 该检查确实执行过）。
/// **不自动修正**：**不借用**邻工位的包络、不拿别的工位的刀顶替。
///
/// @param part      分区号
/// @param stations  逐工位输入数组
/// @param nStations 工位数
/// @param ctx       接收每工位的上下文（**已判**的工位填包络与刃径）
/// @return `XN_OK`；`structSize` 不符 / `station` 与下标不匹配 ⇒ `XN_BAD_PARAM`；
///         刀具句柄属其它分区 ⇒ `XN_WRONG_PARTITION`；句柄悬空 ⇒ 如实上报；
///         刃径非法（`<= 0` 或非有限）或包络非有限 ⇒ `XN_BAD_PARAM`
XnStatus sPrepareStations(int32_t part, const XnGougeStation* stations, int32_t nStations,
                           XnGougeStationCtx* ctx)
{
    if (stations == nullptr && nStations > 0) {
        return XN_BAD_PARAM;
    }
    if (nStations > 0 && ctx == nullptr) {
        return XN_BAD_PARAM;
    }
    for (int32_t k = 0; k < nStations; ++k) {
        if (stations[k].structSize != static_cast<int32_t>(sizeof(XnGougeStation))) {
            return XN_BAD_PARAM;
        }
        if (stations[k].station != k) {
            // 工位号与下标不匹配 ⇒ **不裁剪、不投影、不静默忽略**（照实报错）。
            return XN_BAD_PARAM;
        }
        if (stations[k].stock == nullptr || stations[k].tool == XN_HANDLE_NULL) {
            ctx[k].judged = 0;   // 缺包络或缺刀 ⇒ 该工位**不判**
            continue;
        }
        if (XN_HANDLE_PARTITION(stations[k].tool) != part) {
            // 跨分区引用（与 `XnSim_CheckGougeEx` **同款纪律**）：拿到的刀径**不是
            // 调用方以为的那把刀** ⇒ 显式拒绝（不静默替它判）。
            return XN_WRONG_PARTITION;
        }
        XnTool toolData = {};
        const XnStatus stTool = XnTool_Ask(stations[k].tool, &toolData);
        if (stTool != XN_OK) {
            return stTool;   // 句柄悬空：如实上报，不改写调用方出参
        }
        if (!std::isfinite(toolData.dia) || !(toolData.dia > 0.0)) {
            return XN_BAD_PARAM;   // 刃径 ⇒ 包络半径无来源 ⇒ 不判（但**不夹值**）
        }
        XnStockModelInfo info = {};
        info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
        const XnStatus stInfo = XnStockQuery_Info(stations[k].stock, &info);
        if (stInfo != XN_OK) {
            return stInfo;
        }
        // 有限性守卫：`XnStockQuery_Info` 已拒非有限包围盒（W82 / rev6），此处
        // **再挡一层**（本层自己拿它做算术 ⇒ 判据遇 NaN 恒假 ⇒ 静默漏报）。
        if (!sVec3Finite(info.bbMin) || !sVec3Finite(info.bbMax)) {
            return XN_BAD_PARAM;
        }
        ctx[k].bbMin = info.bbMin;
        ctx[k].bbMax = info.bbMax;
        ctx[k].r = toolData.dia * 0.5;
        ctx[k].judged = 1;
    }
    return XN_OK;
}

/// 判定遍：逐 Move 判越界（**每条 Move 用它所属工位的包络与刃径**）。
///
/// **工位归属**：IR 里的 `XN_LINK_STATION` 标记**按索引升序**出现 ⇒ 第 j 个标记
/// **开启**第 j 个工位（0 起）⇒ **n 个标记 = n 个工位**；**第一个标记之前的那段
/// 刀位归第 0 工位**（L8 给那一段的工位号**标签**是 −1，**归属**归第 0 工位）
/// ⇒ 刀路里的**每一条**切削 Move 都**有且只有一个**主人 ⇒ "全检"**不会**留下
/// **没判**的刀位。
///
/// **两遍扫描的判定遍**：**此后不再失败** ⇒ 命中缓冲**不会被半写**。
/// **遍历按 Move 序号升序**（P6：结果与串行**逐位一致**）⇒ 命中也按序号升序产出。
///
/// @param tp       刀路（只读）
/// @param ctx      每工位的上下文（**已判**的工位带包络与刃径；**已判**标志与命中
///                 计数**就地**回填）
/// @param nStations 工位数
/// @param hitsBuf  命中缓冲（可空 = 只计数不落笔）
/// @param capHits  命中缓冲容量
/// @param out      接收产物
/// @return `XN_OK`（判定遍**不再失败**）
XnStatus sJudgeStations(const XnToolpath* tp, XnGougeStationCtx* ctx, int32_t nStations,
                         XnSimHit* hitsBuf, int32_t capHits, XnGougeStationsOutcome* out)
{
    if (tp == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t n = XnToolpath_Count(tp);
    XnGougeStationsOutcome oc;
    oc.nTotal = 0;
    oc.nWritten = 0;
    oc.maxDepth = 0.0;
    oc.truncated = 0;
    oc.nUnjudged = 0;
    for (int32_t k = 0; k < nStations; ++k) {
        if (ctx[k].judged == 0) {
            oc.nUnjudged += 1;   // 缺包络或缺刀 ⇒ 该工位**未判**
        }
    }
    int32_t cur = -1;   // 当前工位号（−1 = 还在第一个标记之前）
    for (int32_t i = 0; i < n; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(tp, i, &mv) != XN_OK || mv == nullptr) {
            continue;   // 预检已证可取 ⇒ **不可达**；此处不返回错误（避免半写）
        }
        if (xn_sim_station::IsStationMark(mv)) {
            ++cur;      // 标记**开启**下一个工位（0 起；标记**本身**属该工位）
        }
        const int32_t owner = xn_sim_station::OwnerOf(cur);   // 标记之前的那段归第 0 工位
        if (owner >= nStations) {
            continue;   // 无此工位（刀路无标记 ⇒ 无工位可判）
        }
        if (!sIsGougeJudged(mv->kind)) {
            continue;   // 快移 / 停留 / 进退刀 / 刀轴渐变：**不判**
        }
        if (ctx[owner].judged == 0) {
            continue;   // 该工位缺包络或缺刀 ⇒ **不判**（且**不借用**邻工位的包络）
        }
        XnSimHit hit = {};
        if (!sJudgeGouge(mv->pt, ctx[owner].r, ctx[owner].bbMin, ctx[owner].bbMax, &hit)) {
            continue;
        }
        hit.target = XN_SIM_STOCK;        // 命中对象：**毛坯**（越出毛坯边界）
        hit.kind = XN_HIT_CUTTING_EDGE;   // 命中部位：**切削刃口**
        hit.moveIndex = i;                // 可审计性：**整条 IR 里的 Move 序号**
        oc.nTotal += 1;
        if (oc.nWritten < capHits && hitsBuf != nullptr) {
            hitsBuf[oc.nWritten] = hit;
            oc.nWritten += 1;
            if (hit.depth > oc.maxDepth) {
                oc.maxDepth = hit.depth;  // 只覆盖**已写入**的条目（同 `Report.cpp`）
            }
            ctx[owner].nGouge += 1;       // **逐工位**计数（只计已写入的）
            if (hit.depth > ctx[owner].maxGouge) {
                ctx[owner].maxGouge = hit.depth;
            }
        }
    }
    oc.truncated = (oc.nTotal > oc.nWritten) ? 1 : 0;
    *out = oc;
    return XN_OK;
}

}  // namespace

/**
 * @brief 对一条刀路执行完整仿真（材料去除 + 过切 + 碰撞）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in]     op    工序句柄（提供刀具与残料模型归属；可空 = 无工序上下文）。
 * @param[in]     tp    刀路（只读）。
 * @param[in]     mach  机床句柄（可空 = 跳过碰撞检查，快移工时不可算）。
 * @param[in]     opts  仿真选项（可空 = 默认）。
 * @param[in,out] stock 残料模型（可空；非空且 `opts->updateStock` 时就地更新）。
 * @param[out]    rep   接收报告（`rep->structSize` 必须为 `sizeof(XnSimReport)`）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符或句柄跨区。
 * @retval XN_WRONG_PARTITION `op` / `mach` 属其它分区。
 * @retval XN_SIM_FAULT 执行失败（原因见 `rep->fault`；如空刀路 → `XN_SIM_INPUT`）。
 * @retval XN_NOT_IMPLEMENTED 调用方要求残料权威更新，但推进引擎尚未实现
 *         （XK 未接入）——**不静默降级为"按名义余量清根"**。
 * @note **本入口交付的是"部分完成"的报告**：XK 未接入时，材料去除与过切检测的
 *       **"工件成品面"那一类**（扫掠体 vs 工件的 B-Rep 包含判定）**无法执行**
 *       ⇒ 计入 `rep->nSkipped` 且对应覆盖位**不置位**；`rep->fault` 置
 *       `XN_SIM_OTHER` 表明"这份报告不完整"。**时间轴与统计是真实计算并照常
 *       交付**（`cutTimeSec` / `totalTimeSec` / `nSpeedCapped`）。
 *       **过切的"高度场可判"两类已落地**（D-145）：调用方给了残料模型
 *       （`stock`）且工序带刀具时 ⇒ 该类**真实执行** ⇒ 覆盖位
 *       `XN_CLASHCOV_GOUGE_STOCK` **置位**（**被置位 ⟺ 确实判过**，D-18），
 *       命中数与最大过切深度写入 `rep->nGouge` / `rep->nHits` / `rep->maxGouge`
 *       与 `opts->hits`；否则该类**未执行** ⇒ 覆盖位**不置位**。
 *       **几何字段（`removedVol` / `stockLeft` / `toolLifePct`）保持 0 且不得
 *       被读作"没有切到料"**——调用方**必须**先读 `rep->fault`、
 *       `rep->coverage` 与 `rep->nSkipped`。
 * @note **覆盖位的"全检语义"（W112-A）**：多工位刀路（IR 含 `XN_LINK_STATION`
 *       标记）下，本门面同样只拿到**一份**毛坯包络（`stock`）与**一把**刀
 *       （工序上下文）⇒ 无法保证各工位用的是各自的包络/刃径 ⇒ 覆盖位**只有
 *       "每个工位段都判过"才置位** ⇒ 本波**不置位**（"没判全"绝不读成"已检
 *       且干净"），且 `rep->nSkipped` **+1**（能力缺失：缺每工位的包络与刃径；
 *       **归因不可得**）。**命中照常产出**（保守方向 D-98）。**单工位（零
 *       标记）⇒ 逐字节不变**。
 * @note **检出过切不是错误码**：过切与碰撞走 `nGouge` / `nClash` 与覆盖位披露，
 *       不走 `XN_SIM_FAULT`（全局铁律）。
 */
XnStatus XnSim_Run(int32_t part, XnHandle op, const XnToolpath* tp,
                   XnHandle mach, const XnSimOpts* opts, XnStockModel* stock,
                   XnSimReport* rep)
{
    if (rep == nullptr) {
        return XN_BAD_PARAM;
    }
    if (rep->structSize != static_cast<int32_t>(sizeof(XnSimReport))) {
        return XN_BAD_PARAM;
    }
    if (tp == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStatus stHits = sCheckHitsBuffer(opts);
    if (stHits != XN_OK) {
        return stHits;
    }
    // ── 并行档位：本门面**只有串行档** ⇒ 请求并行档时**显式拒绝** ──────────
    //
    // **不留假开关**：接住请求再照样串行跑，会让调用方以为并行档已生效。
    // P6：并行档落地后，结果必须与串行**逐位一致**（遍历按 Move 序号升序）。
    if (opts != nullptr && opts->parallel > 1) {
        return XN_NOT_IMPLEMENTED;  // 失败路径：不改写调用方出参
    }
    if (opts != nullptr && opts->voxel < 0) {
        return XN_BAD_PARAM;       // 非法分辨率（负值）：在动手之前就拒
    }
    /* **第三类浮点入参（D-94）·进给倍率**：本门面**读** `opts->feedOverride`
       （`sRunTimeline` → `sEffectiveFeed` 的 `feed *= feedOverride`，src/Sim/Sim.cpp:249）
       ⇒ 非有限时的后果是**静默的错数**，不是"不知道"：
         · `+Inf` ⇒ `feed *= Inf` ⇒ `段长/Inf = 0` ⇒ **切削工时被算成 0**
           （总工时随之低估 ⇒ 节拍 / 报价失真，且报 `XN_OK` ⇒ 无任何痕迹）；
         · `NaN` ⇒ `feedOverride > 0.0` **恒假** ⇒ 倍率被**静默丢弃** ⇒ 工时按
           **名义**进给算 ⇒ 调用方要求的倍率**根本没生效**，同样无任何痕迹。
       本入口**有错误码通道**（返回 `XnStatus`，`XN_BAD_PARAM` 已在契约里）
       ⇒ 沿 D-89 ③ 的口径：非有限 ⇒ `XN_BAD_PARAM`（**不夹值、不换缺省**）。
       判据置于**任何落笔之前** ⇒ `rep` 一个字节都不动（失败路径不改写出参）。
       ⚠️ **只判非有限**：`<= 0` = "用机床默认"（`Sim.h` 头注；D-187 ①：**负数与 0
       同义**，都取机床默认；机床无可用默认 ⇒ 1.0 不缩放）、`> 0` = 显式因子
       ⇒ **都是合法值，不拒**（D-93：精确可表示量用位模式硬判据，判据不扩大）。 */
    if (opts != nullptr && !std::isfinite(opts->feedOverride)) {
        return XN_BAD_PARAM;       // 非有限倍率：在动手之前就拒（`rep` 不动）
    }
    if (op != XN_HANDLE_NULL && XN_HANDLE_PARTITION(op) != part) {
        return XN_WRONG_PARTITION;
    }
    if (mach != XN_HANDLE_NULL && XN_HANDLE_PARTITION(mach) != part) {
        return XN_WRONG_PARTITION;
    }
    if (XnToolpath_Count(tp) <= 0) {
        rep->fault = XN_SIM_INPUT;  // 空刀路：失败**原因出参**，其余字段不动
        return XN_SIM_FAULT;
    }

    // ── 机床（可空）：快移速率 / 定位稳定时间 / 主轴转速上限 / **默认进给倍率** ──
    double rapidRate = 0.0;
    double settleSec = 0.0;
    double spindleRpmMax = 0.0;
    double machFeedDefault = 1.0;      // 机床默认进给倍率（D-183 ①：因子；无机床 ⇒ 1.0）
    if (mach != XN_HANDLE_NULL) {
        XnMachine machData = {};
        const XnStatus st = XnMachine_Ask(mach, &machData);
        if (st != XN_OK) {
            return st;  // 句柄悬空：如实上报，不改写调用方出参
        }
        rapidRate = sRapidRate(&machData);
        settleSec = static_cast<double>(machData.settleTimeMs) / 1000.0;
        spindleRpmMax = static_cast<double>(machData.spindle.rpmMax);
        machFeedDefault = machData.feedOverride;
    }

    // ── 刀具（**经工序取得**）：恒线速段的实际进给反算需要刀径；过切判定的
    //    **刀刃包络半径**同样来自它（**同一来源，不另造一套**）────────────────
    double toolDia = 0.0;
    XnHandle opTool = XN_HANDLE_NULL;
    if (op != XN_HANDLE_NULL) {
        XnOperation opAttr = {};
        const XnStatus st = XnOperation_Ask(op, &opAttr);
        if (st != XN_OK) {
            return st;
        }
        if (opAttr.tool != XN_HANDLE_NULL) {
            XnTool toolData = {};
            const XnStatus stTool = XnTool_Ask(opAttr.tool, &toolData);
            if (stTool != XN_OK) {
                return stTool;
            }
            toolDia = toolData.dia;
            opTool = opAttr.tool;
        }
    }

    // ── 阶段 A：时间轴与统计（纯簿记，真做）────────────────────────────────
    XnSimTimeline tl;
    /* **进给倍率的缺省来源在此解析**（D-183 ① ② + 追加裁定 ② + D-187 ① 订正）：
       门面**有**机床句柄 ⇒ `opts->feedOverride <= 0` ⇒ 取**机床默认倍率**（无机床
       ⇒ 1.0 ⇒ 不缩放）；`> 0` ⇒ 用该显式因子。**与工时层既有归一逐字同款**
       （`src/Sim/Time.cpp`）⇒ 门面与直调**不再分叉**。解析出的**最终因子**作为
       **既有实参**下传（**不给工时层追加机床参数**，ABI 冻结，D-153 ③）。 */
    const XnStatus stTl = sRunTimeline(tp, toolDia, spindleRpmMax, rapidRate,
                                        settleSec,
                                        sResolveFeedOverride(
                                            (opts != nullptr) ? opts->feedOverride : 0.0,
                                            machFeedDefault),
                                        &tl);
    if (stTl != XN_OK) {
        return stTl;
    }

    // ── 阶段 B：残料权威更新（**仅在调用方显式要求时**执行）────────────────
    //
    // 残料来源三态（D-15）与"预测残料不得被权威更新"（06 篇 §4.6）的判据在
    // `XnRemove_Apply` 内执行；本门面只负责把它的结论如实上抛，绝不代为降级。
    if (opts != nullptr && opts->updateStock != 0) {
        if (stock == nullptr) {
            rep->fault = XN_SIM_INPUT;  // 无残料模型：失败原因出参
            return XN_SIM_FAULT;
        }
        XnRemoveRequest req = {};
        req.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        req.tp = tp;
        req.opts = nullptr;
        const XnStatus stRem = XnRemove_Apply(part, &req, stock);
        if (stRem != XN_OK) {
            return stRem;  // XN_BAD_PARAM（预测残料污染）/ XN_NOT_IMPLEMENTED
        }
    }

    // ── 阶段 B'：体素分辨率与网格规模（**分辨率过高 ⇒ XN_SIM_MEMORY**）──────
    //
    // `voxel` 是残料/干涉判定的分辨率：网格必须覆盖**模型**（残料包围盒）；
    // 残料模型不可得时以**刀路扫掠包围盒**为下界（只用于核算规模，登记在
    // 文件头，不冒充模型）。格数按三次方增长 ⇒ 分辨率过高即内存不足，
    // 这正是 `XN_SIM_MEMORY` 的分类语义（"内存不足（体素分辨率过高）"）。
    // （负值分辨率已在动手之前被拒。）
    XnVec3 bbMin = {};
    XnVec3 bbMax = {};
    bool haveBox = false;
    if (stock != nullptr && stock->structSize == static_cast<int32_t>(sizeof(XnStockModel))) {
        bbMin = stock->bbMin;
        bbMax = stock->bbMax;
        haveBox = true;
    }
    if (!haveBox) {
        const XnStatus stExt = sToolpathExtent(tp, &bbMin, &bbMax);
        if (stExt == XN_OK) {
            haveBox = true;
        }
    }
    if (haveBox) {
        const double voxel = sResolveVoxel(opts, bbMin, bbMax);
        if (voxel > 0.0) {
            const int64_t cells = sGridCells(bbMin, bbMax, voxel);
            if (cells > kVoxelCellsMax) {
                rep->fault = XN_SIM_MEMORY;  // 体素分辨率过高：失败原因出参
                return XN_SIM_FAULT;
            }
        }
        // 分辨率不可解（范围不可得）时**不猜**：材料阶段照旧按"未执行"披露
    }

    // ── 阶段 C：过切检测（**"高度场可判"的两类已落地**；"工件成品面"那一类
    //    仍因能力缺失而未执行）────────────────────────────────────────────
    //
    // **与 `XnSim_CheckGougeEx` 走同一内核**（`sRunGougeStock`）⇒ 两处口径
    // **逐位一致**（P6）。刀具**从工序上下文**取（`op->tool`，与本文件既有
    // 的"恒线速段反算进给"同一来源 ⇒ 不另造一套）；残料模型来自 `stock`
    // 形参。
    //
    // **未判定的类**（刀刃是否越出**工件成品面**）⇒ 不置覆盖位、计入
    // `nSkipped`（见下）⇒ 调用方不会把"已检且干净"读成"没有过切"（D-18）。
    uint32_t coverage = 0;
    int32_t nGougeHits = 0;
    int32_t nHitRecords = 0;
    double maxGouge = 0.0;
    bool gougeTruncated = false;
    bool gougeStockJudged = false;   // "高度场可判"那一类**确实执行过**
    int32_t nStation = 0;            // 刀路里的工位数（W112-A）
    if (stock != nullptr && opTool != XN_HANDLE_NULL && std::isfinite(toolDia) &&
        toolDia > 0.0) {
        XnStockModelInfo info = {};
        info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
        const XnStatus stInfo = XnStockQuery_Info(stock, &info);
        if (stInfo == XN_OK && sVec3Finite(info.bbMin) && sVec3Finite(info.bbMax)) {
            XnGougeOutcome oc;
            const XnStatus stGouge = sRunGougeStock(
                tp, info.bbMin, info.bbMax, toolDia,
                (opts != nullptr) ? opts->hits : nullptr,
                (opts != nullptr) ? opts->capHits : 0, &oc);
            if (stGouge == XN_OK) {
                gougeStockJudged = true;
                nStation = oc.nStation;
                /* **覆盖位的"全检语义"**（W112-A）：多工位刀路（IR 含
                   `XN_LINK_STATION` 标记）下，本门面同样只有**一份**毛坯包络与
                   **一把**刀 ⇒ 覆盖位**只有"每个工位段都判过"才置位** ⇒ 本波
                   **不置位**（"没判全"绝不读成"已检且干净"，D-18）。**命中照常
                   产出**（保守方向 D-98）。*/
                if (oc.nStation < 1) {
                    coverage |= XN_CLASHCOV_GOUGE_STOCK;   // **确实判过**（D-18）
                }
                nGougeHits = oc.nWritten;
                nHitRecords = oc.nWritten;
                maxGouge = oc.maxDepth;
                gougeTruncated = (oc.truncated != 0);
            }
        }
        // 残料包络不可得 / 判据跑不起来 ⇒ 该类**未执行** ⇒ **不置**覆盖位
        // （"没检查"绝不冒充"检查过且没问题"）⇒ 报告的 `fault` 仍是
        // `XN_SIM_OTHER`（不完整）⇒ 调用方据此知道这份报告不可作最终依据。
    }

    // ── 阶段 D：碰撞检测（门面级无几何后端注入点 ⇒ 未执行，如实披露）──────
    //
    // 真实实现见 `XnSimClash_Check`（`Clash.cpp`，带注入后端时可真实执行）。
    // 此处按 D-18 计入 `nSkipped` 并**不置**对应覆盖位。
    int32_t nSkipped = 0;
    nSkipped += 1;  // 材料去除（网格体素推进）：XK 未接入
    nSkipped += 1;  // 过切检测（扫掠体 vs 工件成品面）：XK 未接入
    // 刀柄/主轴头碰撞检查：**只在被请求时**才计入"因能力缺失而未执行"——
    // `checkHolder` 关闭 ⇒ 该检查不在请求集内 ⇒ 不计入（否则用户关了检查却
    // 仍被告知"报告不完整"，那是**误披露**）。
    if (opts == nullptr || opts->checkHolder != 0) {
        nSkipped += 1;  // 碰撞检测（几何后端）：门面无注入点
    }
    // **多工位**（IR 含 `XN_LINK_STATION` 标记）且"高度场可判"那一类**确实执行
    // 过** ⇒ 缺"每工位的毛坯包络与刃径"（**能力缺失**）⇒ 计入 `nSkipped`
    // （计数是**项**不是**工位数** ⇒ 只 +1；**归因不可得**）⇒ 覆盖位按"全检
    // 语义"保持未置位。⚠️ 那一类**压根没执行**时**不重复计**（能力缺失的根因
    // 已被上方的"未执行"披露覆盖 ⇒ 再 +1 属**重复披露**）。
    if (gougeStockJudged && nStation >= 1) {
        nSkipped += 1;  // 逐工位的毛坯包络与刃径：本波只有一份/一把
    }

    // ── 交付报告（成功路径一次性写全）──────────────────────────────────────
    sInitReport(rep);
    rep->cutTimeSec = tl.cutTimeSec;
    rep->totalTimeSec = tl.totalTimeSec;
    rep->nSpeedCapped = tl.nSpeedCapped;
    rep->nSkipped = nSkipped;
    rep->coverage = coverage;   // **只置位确实执行过的检查**（D-18）
    rep->nHits = nHitRecords;
    rep->nGouge = nGougeHits;
    rep->maxGouge = maxGouge;
    rep->fault = XN_SIM_OTHER;  // 部分未执行：报告不完整，不可作最终依据
    if (gougeTruncated) {
        // 命中清单**截断** ⇒ 结果不完整（`Clash.cpp` / `Report.cpp` 同款口径：
        // **返回码仍是成功**）⇒ 故障分类取更具体的 `XN_SIM_MEMORY`。
        rep->fault = XN_SIM_MEMORY;
    }
    return XN_OK;
}

/**
 * @brief 仿真门面的**多工位**版本：过切校核按**每工位的包络与刃径**逐工位判。[STABLE]
 * @param[in,out] req 请求（`structSize` 必须为 `sizeof(XnSimStationsReq)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（`part < 0` / `nStations < 0` / `out == NULL` 而 `outCap > 0`
 *         / `outCap < nStations` / `structSize` 不符）。
 * @retval XN_STALE_HANDLE 句柄悬空（`op` / `mach` / 工序的 `tool` / 工位的 `tool`）——
 *         **原样传播**（与 `XnSim_Run` / `XnSim_CheckGougeEx` /
 *         `XnSim_CheckGougeStations` **同款口径**：D-58 / D-69 ——"**属别的分区**"
 *         （`XN_WRONG_PARTITION`）与"**未登记**"（`XN_STALE_HANDLE`）是**两回事**，
 *         **不得**归一）。
 * @note **旧入口 `XnSim_Run` 一个字节未改**（仍是"一份包络/一把刀"的单工位用法）。
 * @note **覆盖位沿用「全检语义」**（D-156 ①）：只有**每个工位段都判过**
 *       （`out[i].judged == 1`）才置 `XN_CLASHCOV_GOUGE_STOCK`；否则**不置位**
 *       ⇒ 调用方**不得**把"没有命中"读成"没切坏"。
 * @note **逐工位缺包络或缺刀** ⇒ 该工位 `judged = 0`、**不判**；汇总覆盖位**不置位**；
 *       `rep->nSkipped += 1`（**归因不可得**）。
 * @note **本入口只改"过切"这一段**：工时与材料**仍按整条刀路**算一次
 *       （逐工位工时/材料属**另一波**——先裁工时口径统一，见 23 篇 D-164）。
 * @note **门面级**的多工位入口：**复用** W123 的逐工位内核（`sCountStations` /
 *       `sPrepareStations` / `sJudgeStations` **一字未改**）⇒ 逐工位判定与
 *       `XnSim_CheckGougeStations` **逐位一致**（**同一套判据**，不另写一套）。
 * @note **工位数**：由 IR 的 `XN_LINK_STATION` 标记**自数**（**不依赖** L8；口径与
 *       L8 **一致**：标记之前 = −1、标记本身及其后 = 该工位号，0 起）⇒ **零标记**
 *       ⇒ 整条刀路归**工位 0**（工位数 = 1）；**n 个标记 = n 个工位** ⇒
 *       `nStations` **必须**等于该工位数（不符 ⇒ `XN_BAD_PARAM`，**不裁剪、不投影、
 *       不静默忽略**——否则会有工位段**无人判**而覆盖位仍置位 ⇒ 谎报"已检且干净"）。
 * @note **命中缓冲**沿用门面的 `opts->hits` / `opts->capHits`（与 `XnSim_Run`
 *       **同款口径**）；容量不足 ⇒ **截断** + `rep->fault = XN_SIM_MEMORY`
 *       （**返回码仍是成功**）⇒ 命中数与 `maxGouge` **只覆盖已写入**的条目。
 * @note **失败路径不改写调用方出参**：`out` / 命中缓冲**逐字节未改写**
 *       （**预检遍零写入**；判定遍**不再失败** ⇒ 无半写）。
 * @note **`rep->fault` 是"失败原因出参"**（**契约的一部分**）：空刀路 ⇒
 *       `XN_SIM_INPUT`、体素分辨率过高 ⇒ `XN_SIM_MEMORY`（**与 `XnSim_Run` 同款**）
 *       ⇒ **写它不违反**"失败路径不改写调用方出参"——那条纪律指的是**其它**出参，
 *       **不含**失败原因出参。`rep` 的**其它**字段在失败路径上**逐字节未改写**。
 */
XnStatus XnSim_RunStations(XnSimStationsReq* req)
{
    // ══ 预检遍（**除失败原因出参 `rep->fault` 外零写入**：不碰 `out` / 命中缓冲，
    //    `rep` 的**其它**字段也不碰）═════════════════════════════════════════════
    if (req == nullptr) {
        return XN_BAD_PARAM;
    }
    if (req->structSize != static_cast<int32_t>(sizeof(XnSimStationsReq))) {
        return XN_BAD_PARAM;
    }
    if (req->part < 0) {
        return XN_BAD_PARAM;
    }
    if (req->nStations < 0 || req->outCap < 0) {
        return XN_BAD_PARAM;
    }
    if (req->tp == nullptr) {
        return XN_BAD_PARAM;
    }
    if (req->stations == nullptr && req->nStations > 0) {
        return XN_BAD_PARAM;
    }
    if (req->out == nullptr && req->outCap > 0) {
        return XN_BAD_PARAM;   // 容量非零却无缓冲：自相矛盾
    }
    if (req->out != nullptr && req->outCap < req->nStations) {
        return XN_BAD_PARAM;   // 逐工位结果**不可截断**（截断 ⇒ "哪些工位判过"看不见）
    }
    if (req->rep != nullptr &&
        req->rep->structSize != static_cast<int32_t>(sizeof(XnSimReport))) {
        return XN_BAD_PARAM;
    }
    const XnSimOpts* opts = req->opts;
    const XnStatus stHits = sCheckHitsBuffer(opts);
    if (stHits != XN_OK) {
        return stHits;
    }
    // ── 并行档位：本门面**只有串行档** ⇒ 请求并行档时**显式拒绝**（同 `XnSim_Run`）
    if (opts != nullptr && opts->parallel > 1) {
        return XN_NOT_IMPLEMENTED;  // 失败路径：不改写调用方出参
    }
    if (opts != nullptr && opts->voxel < 0) {
        return XN_BAD_PARAM;        // 非法分辨率（负值）：在动手之前就拒
    }
    /* **第三类浮点入参（D-94）·进给倍率**：本门面**读** `opts->feedOverride`
       （`sRunTimeline` → `sEffectiveFeed`）⇒ 非有限时的后果是**静默的错数** ⇒
       非有限 ⇒ `XN_BAD_PARAM`（**不夹值、不换缺省**；与 `XnSim_Run` **同款判据**）。
       判据置于**任何落笔之前** ⇒ `out` / `rep` 一个字节都不动。 */
    if (opts != nullptr && !std::isfinite(opts->feedOverride)) {
        return XN_BAD_PARAM;
    }
    if (req->op != XN_HANDLE_NULL && XN_HANDLE_PARTITION(req->op) != req->part) {
        return XN_WRONG_PARTITION;
    }
    if (req->mach != XN_HANDLE_NULL && XN_HANDLE_PARTITION(req->mach) != req->part) {
        return XN_WRONG_PARTITION;
    }
    if (XnToolpath_Count(req->tp) <= 0) {
        /* **空刀路 ⇒ `XN_SIM_INPUT`**（与 `XnSim_Run` **同款**）：`rep->fault` 是
           **失败原因出参**（契约的一部分）⇒ **写它不违反**"失败路径不改写调用方
           出参"（那条纪律指的是**其它**出参）。其余出参（`out` / 命中缓冲）**仍
           不改写**。 */
        if (req->rep != nullptr) {
            req->rep->fault = XN_SIM_INPUT;  // 空刀路：失败**原因出参**
        }
        return XN_SIM_FAULT;
    }

    // ── 机床（可空）：快移速率 / 定位稳定时间 / 主轴转速上限 / **默认进给倍率** ──
    double rapidRate = 0.0;
    double settleSec = 0.0;
    double spindleRpmMax = 0.0;
    double machFeedDefault = 1.0;      // 机床默认进给倍率（D-183 ①：因子；无机床 ⇒ 1.0）
    if (req->mach != XN_HANDLE_NULL) {
        XnMachine machData = {};
        const XnStatus st = XnMachine_Ask(req->mach, &machData);
        if (st != XN_OK) {
            return st;  // 句柄悬空：**原样传播**（`XN_STALE_HANDLE`），不改写调用方出参
        }
        rapidRate = sRapidRate(&machData);
        settleSec = static_cast<double>(machData.settleTimeMs) / 1000.0;
        spindleRpmMax = static_cast<double>(machData.spindle.rpmMax);
        machFeedDefault = machData.feedOverride;
    }

    // ── 工序（可空）：**恒线速段的实际进给反算**需要刀径（**同一来源**，与旧
    //    门面一致：工时**按整条刀路**算一次 ⇒ 与旧入口**同口径**）────────────
    double toolDia = 0.0;
    if (req->op != XN_HANDLE_NULL) {
        XnOperation opAttr = {};
        const XnStatus st = XnOperation_Ask(req->op, &opAttr);
        if (st != XN_OK) {
            return st;  // 句柄悬空：**原样传播**（`XN_STALE_HANDLE`）
        }
        if (opAttr.tool != XN_HANDLE_NULL) {
            XnTool toolData = {};
            const XnStatus stTool = XnTool_Ask(opAttr.tool, &toolData);
            if (stTool != XN_OK) {
                return stTool;  // 句柄悬空：**原样传播**（`XN_STALE_HANDLE`）
            }
            toolDia = toolData.dia;
        }
    }

    // ── 阶段 A：时间轴与统计（**整条刀路算一次**；纯簿记，真做）────────────
    XnSimTimeline tl;
    /* **进给倍率的缺省来源在此解析**（D-183 ① ② + 追加裁定 ② + D-187 ① 订正）：
       与 `XnSim_Run` **同款**——门面**有**机床句柄 ⇒ `opts->feedOverride <= 0` ⇒
       取**机床默认倍率**（无机床 ⇒ 1.0）；`> 0` ⇒ 用该显式因子。两个门面**必须
       同口径**（D-182 ③「必须同波统一口径」）⇒ 同一助手、同一规则；且**与工时层
       既有归一逐字同款** ⇒ 门面与直调**不再分叉**。 */
    const XnStatus stTl = sRunTimeline(req->tp, toolDia, spindleRpmMax, rapidRate,
                                        settleSec,
                                        sResolveFeedOverride(
                                            (opts != nullptr) ? opts->feedOverride : 0.0,
                                            machFeedDefault),
                                        &tl);
    if (stTl != XN_OK) {
        return stTl;
    }

    // ── 工位边界：**本层自数** IR 里的 `XN_LINK_STATION` 标记（**不依赖** L8 的
    //    `XnIkMoveSolve.station`——仿真**不必然**先跑 IK；口径与 L8 **一致**：
    //    标记之前 = −1、标记本身及其后 = 该工位号，0 起）──────────────────────
    //    **零标记 ⇒ 整条刀路归工位 0** ⇒ 工位数 = 1（与 W123 的"零标记 ⇒ 无工位
    //    可判"**刻意不同**：门面级必须能把**单工位**刀路也纳入"全检"口径）。
    int32_t nMark = 0;
    XnStatus st = sCountStations(req->tp, &nMark);
    if (st != XN_OK) {
        return st;   // 刀路取不到 / 切削类 Move 的刀尖坐标非有限（如实上报）
    }
    const int32_t nStationTotal = xn_sim_station::StationTotal(nMark);
    if (req->nStations != nStationTotal) {
        // 工位数与刀路里的工位标记数不符 ⇒ **不裁剪、不投影、不静默忽略**：
        // 若"少给"则有工位段**无人判**而覆盖位仍可能置位 ⇒ 谎报"已检且干净"
        // （D-18 反例）；若"多给"则多出来的工位**并不存在**（`stations[k].station`
        // 与"第 k 个工位"无从对应）⇒ 与 `sPrepareStations` 的 `station == k`
        // 判据**同款**（照实报错）。
        return XN_BAD_PARAM;
    }

    // ── 工位上下文（**临时 Arena**；分配失败**如实报** `XN_OOM`）───────────
    XnArena* owned = nullptr;
    st = XnArena_Create(&owned, nullptr);
    if (st != XN_OK) {
        return st;
    }
    XnGougeStationCtx* ctx = nullptr;
    if (req->nStations > 0) {
        st = XN_ARENA_NEW(owned, XnGougeStationCtx, req->nStations, &ctx);
        if (st != XN_OK) {
            XnArena_Destroy(owned);
            return st;   // `XN_OOM`：如实上报，**不静默降级**为"不判"
        }
    }
    // ── 预检遍 ②：逐工位输入的**校验与取数**（**不写调用方出参**）────────────
    st = sPrepareStations(req->part, req->stations, req->nStations, ctx);
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return st;   // 句柄悬空：**原样传播**（`XN_STALE_HANDLE`）；尚未落笔 ⇒
                     // `out` / `rep` / 命中缓冲 **逐字节未改写**
    }

    // ── 阶段 B：残料权威更新（**仅在调用方显式要求时**执行；**整条刀路**一次）─
    //    （与 `XnSim_Run` **同款**：推进引擎依赖真实几何，XK 未接入 ⇒ 如实返回
    //    `XN_NOT_IMPLEMENTED` 且**不写残料**——绝不静默降级。）
    if (opts != nullptr && opts->updateStock != 0) {
        if (req->stock == nullptr) {
            XnArena_Destroy(owned);
            return XN_SIM_FAULT;   // 无残料模型（**不改写调用方出参**）
        }
        XnRemoveRequest rq = {};
        rq.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        rq.tp = req->tp;
        rq.opts = nullptr;
        const XnStatus stRem = XnRemove_Apply(req->part, &rq, req->stock);
        if (stRem != XN_OK) {
            XnArena_Destroy(owned);
            return stRem;
        }
    }

    // ── 阶段 B'：体素分辨率与网格规模（**分辨率过高 ⇒ 失败**）──────────────
    //    （与 `XnSim_Run` **同款**：`voxel` 是残料/干涉判定的分辨率 ⇒ 网格过密
    //    即内存不足 ⇒ `XN_SIM_MEMORY` 的分类语义。本入口**写** `rep->fault`
    //    （**失败原因出参** ⇒ 契约的一部分；**不违反**"失败路径不改写调用方出参"
    //    ——那条纪律指的是**其它**出参）；其余出参（`out` / 命中缓冲）**不改写**。）
    XnVec3 bbMin = {};
    XnVec3 bbMax = {};
    bool haveBox = false;
    if (req->stock != nullptr &&
        req->stock->structSize == static_cast<int32_t>(sizeof(XnStockModel))) {
        bbMin = req->stock->bbMin;
        bbMax = req->stock->bbMax;
        haveBox = true;
    }
    if (!haveBox) {
        const XnStatus stExt = sToolpathExtent(req->tp, &bbMin, &bbMax);
        if (stExt == XN_OK) {
            haveBox = true;
        }
    }
    if (haveBox) {
        const double voxel = sResolveVoxel(opts, bbMin, bbMax);
        if (voxel > 0.0) {
            const int64_t cells = sGridCells(bbMin, bbMax, voxel);
            if (cells > kVoxelCellsMax) {
                XnArena_Destroy(owned);
                if (req->rep != nullptr) {
                    req->rep->fault = XN_SIM_MEMORY;  // 体素分辨率过高：失败**原因出参**
                }
                return XN_SIM_FAULT;   // 体素分辨率过高（其余出参**不改写**）
            }
        }
        // 分辨率不可解（范围不可得）时**不猜**：材料阶段照旧按"未执行"披露
    }

    // ══ 判定遍（**此后不再失败** ⇒ 出参不会被半写）══════════════════════════
    XnGougeStationsOutcome oc;
    st = sJudgeStations(req->tp, ctx, req->nStations,
                        (opts != nullptr) ? opts->hits : nullptr,
                        (opts != nullptr) ? opts->capHits : 0, &oc);
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return st;   // 不可达（判定遍不再失败）⇒ 仍按"失败不改写出参"处置
    }

    // ── 交付：逐工位结果（成功路径一次性写全）──────────────────────────────
    if (req->out != nullptr) {
        for (int32_t k = 0; k < req->nStations; ++k) {
            req->out[k].structSize = static_cast<int32_t>(sizeof(XnGougeStationResult));
            req->out[k].station = k;
            req->out[k].judged = ctx[k].judged;
            req->out[k].nGouge = ctx[k].nGouge;
            req->out[k].maxGouge = ctx[k].maxGouge;
        }
    }
    // ── 交付：汇总报告（成功路径一次性写全；**与旧入口同口径**）────────────
    if (req->rep != nullptr) {
        sInitReport(req->rep);
        req->rep->cutTimeSec = tl.cutTimeSec;
        req->rep->totalTimeSec = tl.totalTimeSec;
        req->rep->nSpeedCapped = tl.nSpeedCapped;
        req->rep->nHits = oc.nWritten;
        req->rep->nGouge = oc.nWritten;      // **等于**各工位 `nGouge` 之和
        req->rep->maxGouge = oc.maxDepth;
        /* **覆盖位的"全检语义"**（D-156 ①）：只有**每个工位段都判过**
           （每个 `out[i].judged == 1`）才置位 ⇒ 否则"没判全"绝不读成"已检且
           干净"（D-18）。**命中照常产出**（保守方向 D-98）。*/
        if (req->nStations > 0 && oc.nUnjudged == 0) {
            req->rep->coverage |= XN_CLASHCOV_GOUGE_STOCK;
        }
        /* `nSkipped` 的口径（与旧入口 `XnSim_Run` **同款**）：材料去除 + "工件
           成品面"那一类（XK 未接入 ⇒ 未执行）+ 碰撞检测（**仅在请求集内**时）
           ⇒ **另**加每个**未判**工位 **1** 项（**项**，不是工位数；**归因不可得**）。*/
        int32_t nSkipped = 0;
        nSkipped += 1;  // 材料去除（网格体素推进）：XK 未接入
        nSkipped += 1;  // 过切检测（扫掠体 vs 工件成品面）：XK 未接入
        if (opts == nullptr || opts->checkHolder != 0) {
            nSkipped += 1;  // 碰撞检测（几何后端）：门面无注入点
        }
        nSkipped += oc.nUnjudged;  // **逐工位**缺包络/缺刀（各 1 项）
        req->rep->nSkipped = nSkipped;
        req->rep->fault = XN_SIM_OTHER;  // 部分未执行：报告不完整，不可作最终依据
        if (oc.truncated != 0) {
            // 命中清单**截断** ⇒ 结果不完整（**返回码仍是成功**，与旧入口同款口径）
            req->rep->fault = XN_SIM_MEMORY;
        }
    }
    XnArena_Destroy(owned);
    // **命中不是失败**（全局铁律）：检出过切走 `rep->nGouge` / 覆盖位，**不**走
    // 错误码（与门面 `XnSim_Run` **同款口径** ⇒ 单工位时**逐位一致**）。
    return XN_OK;
}

/**
 * @brief 仅做过切检测（跳过材料去除与碰撞）。[STABLE]
 * @param[in]  part 所属分区号。
 * @param[in]  tp   刀路（只读）。
 * @param[in]  opts 仿真选项（`hits` / `capHits` 生效；其余字段忽略）。
 * @param[out] hits 接收命中记录数组（借用视图，指向 `opts->hits`）。
 * @param[out] rep  接收报告（可空）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_NOT_IMPLEMENTED 过切检测依赖真实几何（刀尖轨迹扫掠体 vs 工件的
 *         点-体包含判定），XK 未接入 ⇒ **诚实桩**：不产出任何命中，也不产出
 *         任何"零命中即无过切"的结论。
 * @note **本入口在 XK 接入前不会返回 `XN_OK`**：返回 `XN_OK` 等于宣告
 *       "过切检查已执行且干净"，那是**假绿**（`Sim.h` 的 D-18 条款禁止）。
 */
XnStatus XnSim_CheckGouge(int32_t part, const XnToolpath* tp,
                          const XnSimOpts* opts, XnSimHit* hits, XnSimReport* rep)
{
    if (tp == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStatus stHits = sCheckHitsBuffer(opts);
    if (stHits != XN_OK) {
        return stHits;
    }
    if (rep != nullptr && rep->structSize != static_cast<int32_t>(sizeof(XnSimReport))) {
        return XN_BAD_PARAM;
    }
    (void)part;
    (void)hits;
    return XN_NOT_IMPLEMENTED;
}

/**
 * @brief 过切检测（**高度场可判类别**：刀刃包络**越出毛坯边界** / 穿出毛坯底面）。[EVOLVING]
 * @param[in]  part  所属分区号。
 * @param[in]  tp    刀路（只读）。
 * @param[in]  stock 残料模型（只读；提供毛坯包络）。**必填**。
 * @param[in]  tool  刀具句柄（提供**刃径** ⇒ 刀刃包络半径）。**必填**。
 * @param[in]  opts  仿真选项（`hits` / `capHits` 生效；其余字段忽略）。
 * @param[out] hits  接收命中记录数组（**借用视图**，指向 `opts->hits`；可空）。
 * @param[out] rep   接收报告（可空）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符、`stock` / `tool` 为空、
 *         刃径非法（`<= 0` 或非有限）、残料包络非有限，或**切削类** Move 的
 *         刀尖坐标非有限。
 * @retval XN_WRONG_PARTITION `tool` 句柄属其它分区（与本层 `XnSim_Run` /
 *         `XnSim_CheckClash` 同款纪律）。
 * @retval XN_SIM_GOUGE_FOUND 检出过切（**检查成功**⇒ 按 `rep->nGouge` 决策，
 *         不是失败）。
 * @note **判据（与 `Sim.h` rev3 的头注一一对应）**：① **刀刃包络** = 以刀尖
 *       为中心、半径 `r = 刃径/2` 的圆盘（XY 投影）；越出 ⇔ `pt.x - r <
 *       bbMin.x` ∨ `pt.x + r > bbMax.x` ∨ `pt.y - r < bbMin.y` ∨ `pt.y + r >
 *       bbMax.y`；② **刀尖穿出毛坯底面** ⇔ `pt.z < bbMin.z`。
 * @note **贴边不算越界**：判据一律用**严格不等号** ⇒ `pt.x + r == bbMax.x`
 *       （刀刃恰好落在毛坯边界上）是**正常加工状态**，**不**命中。
 * @note **只判切削类 Move**：`FEED` / `ARC` / `HELIX` / `TROCHOID` / `DRILL`；
 *       **快移**（`RAPID`）/ **停留**（`DWELL`）/ **进退刀**（`LEAD_IN` /
 *       `LEAD_OUT`）/ **刀轴渐变**（`ARC_MORPH`）**不判**。
 * @note **覆盖位语义（D-18）**：本入口判完 ⇒ `rep->coverage` 置
 *       `XN_CLASHCOV_GOUGE_STOCK`（**被置位 ⟺ 这两类确实判过**）；而"刀刃是否
 *       越出**工件成品面**"（需工件 B-Rep 的**包含**判定，XK 未接入）**不判**
 *       ⇒ **无对应覆盖位** ⇒ 调用方能区分"**已检且干净**"与"**这一类根本没
 *       检**"（该类同时计入 `rep->nSkipped` ⇒ 报告被标注为**不完整**）。
 * @note **覆盖位的"全检语义"（W112-A）**：多工位刀路（IR 含 `XN_LINK_STATION`
 *       标记）下，本入口只拿到**一份**毛坯包络与**一把**刀 ⇒ 无法保证各工位
 *       用的是各自的包络/刃径 ⇒ 覆盖位**只有"每个工位段都判过"才置位** ⇒
 *       本波**不置位**（"没判全"绝不读成"已检且干净"），且 `rep->nSkipped`
 *       **+1**（能力缺失：缺每工位的包络与刃径；**归因不可得**）。**命中照常
 *       产出**（保守方向 D-98）。**单工位（零标记）⇒ 逐字节不变**。
 * @note **命中缓冲**：写入 `opts->hits`（容量 `opts->capHits`）；`hits` 形参
 *       是它的**借用视图**（`Sim.h` 明写"指向 `opts->hits`"）⇒ 本实现以
 *       `opts->hits` 为准。**超出容量 ⇒ 截断并置 `rep->fault =
 *       XN_SIM_MEMORY`**（与 `Clash.cpp` / `Report.cpp` 同款口径：**返回码
 *       仍是成功**）；`rep->nHits` / `rep->nGouge` 只覆盖**已写入**的条目。
 * @note **失败路径不改写调用方出参**：`rep` 与 `opts->hits` **逐字节未改写**
 *       （所有校验置于任何落笔之前；判定遍**不再失败** ⇒ 无半写）。
 */
XnStatus XnSim_CheckGougeEx(int32_t part, const XnToolpath* tp,
                            const XnStockModel* stock, XnHandle tool,
                            const XnSimOpts* opts, XnSimHit* hits, XnSimReport* rep)
{
    (void)part;
    (void)hits;   // **借用视图**（指向 `opts->hits`）⇒ 权威缓冲是 `opts->hits`

    // ── 守卫（**全部置于任何落笔之前** ⇒ 失败路径 rep / hits 逐字节未改写）──
    if (tp == nullptr || stock == nullptr || tool == XN_HANDLE_NULL) {
        return XN_BAD_PARAM;
    }
    if (XN_HANDLE_PARTITION(tool) != part) {
        // 跨分区引用（与本层 `XnSim_Run` / `XnSim_CheckClash` **同款纪律**）：
        // `XnTool_Ask` 读的是**当前绑定分区**的实体表 ⇒ 句柄属其它分区时，
        // 拿到的刀径**不是调用方以为的那把刀** ⇒ 显式拒绝（不静默替它判）。
        return XN_WRONG_PARTITION;
    }
    if (rep != nullptr && rep->structSize != static_cast<int32_t>(sizeof(XnSimReport))) {
        return XN_BAD_PARAM;
    }
    const XnStatus stHits = sCheckHitsBuffer(opts);
    if (stHits != XN_OK) {
        return stHits;
    }
    // ── 刀具：刃径 ⇒ 刀刃包络半径（`dia <= 0` ⇒ **包络无来源**，不判）─────
    //
    // 有限性守卫：非有限的 `dia` 进 `r = dia/2` ⇒ 后续比较式判据**恒假** ⇒
    // **静默漏报**（D-98：漏报 = 过切）⇒ 显式报错（**不夹值、不换缺省**）。
    XnTool toolData = {};
    const XnStatus stTool = XnTool_Ask(tool, &toolData);
    if (stTool != XN_OK) {
        return stTool;   // 句柄悬空 / 分区不符：如实上报，不改写调用方出参
    }
    if (!std::isfinite(toolData.dia) || !(toolData.dia > 0.0)) {
        return XN_BAD_PARAM;
    }
    // ── 残料包络（**工件系** ⇒ 与刀尖同系 ⇒ 可比）──────────────────────────
    XnStockModelInfo info = {};
    info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    const XnStatus stInfo = XnStockQuery_Info(stock, &info);
    if (stInfo != XN_OK) {
        return stInfo;
    }
    // 有限性守卫：`XnStockQuery_Info` 已拒非有限包围盒（W82 / rev6），此处
    // **再挡一层**（本层自己拿它做算术 ⇒ 判据遇 NaN 恒假 ⇒ 静默漏报）。
    if (!sVec3Finite(info.bbMin) || !sVec3Finite(info.bbMax)) {
        return XN_BAD_PARAM;
    }

    // ── 判定（**唯一一次写命中缓冲的地方**；此后不再失败 ⇒ 无半写）────────
    XnSimHit* buf = (opts != nullptr) ? opts->hits : nullptr;
    const int32_t cap = (opts != nullptr) ? opts->capHits : 0;
    XnGougeOutcome oc;
    const XnStatus stRun = sRunGougeStock(tp, info.bbMin, info.bbMax, toolData.dia,
                                          buf, cap, &oc);
    if (stRun != XN_OK) {
        return stRun;   // 预检失败 ⇒ **尚未落笔** ⇒ rep / hits 逐字节未改写
    }

    // ── 交付报告（成功路径一次性写全）──────────────────────────────────────
    if (rep != nullptr) {
        sInitReport(rep);
        rep->nHits = oc.nWritten;
        rep->nGouge = oc.nWritten;          // 本入口的命中**全部**是过切
        rep->maxGouge = oc.maxDepth;
        /* **覆盖位的"全检语义"**（W112-A）：多工位刀路（IR 含 `XN_LINK_STATION`
           标记）下，本入口只拿到**一份**毛坯包络与**一把**刀 ⇒ **无法保证**各
           工位用的是各自的包络/刃径 ⇒ 覆盖位**只有"每个工位段都判过"才置位**
           ⇒ 本波**不置位**（"没判全"绝不读成"已检且干净"，D-18）。
           ⚠️ **命中照常产出**（保守方向 D-98：宁可多报不可漏报）⇒ **不因不置
           覆盖位就连命中一起吞掉**。*/
        if (oc.nStation < 1) {
            rep->coverage = XN_CLASHCOV_GOUGE_STOCK;   // **确实判过**（D-18）
        }
        // "刀刃是否越出**工件成品面**"那一类**因能力缺失而未执行**（XK 的
        // B-Rep 包含判定未接通）⇒ 计入 `nSkipped` ⇒ 报告被标注为**不完整**
        // ⇒ 调用方不会把"已检且干净"读成"没有过切"（D-18 的核心风险）。
        rep->nSkipped = 1;
        if (oc.nStation >= 1) {
            // **多工位**：缺"每工位的毛坯包络与刃径"（**能力缺失**）⇒ 计入
            // `nSkipped`（计数是**项**不是**工位数** ⇒ 只 +1；**归因不可得**：
            // 本入口拿不到逐工位的残料 ⇒ 无法指出是哪个工位）。
            rep->nSkipped += 1;
        }
        if (oc.truncated != 0) {
            rep->fault = XN_SIM_MEMORY;     // 截断留痕（**返回码仍是成功**）
        }
    }
    if (oc.nTotal > 0) {
        return XN_SIM_GOUGE_FOUND;   // **命中不是失败**（全局铁律）
    }
    return XN_OK;
}

/**
 * @brief **逐工位**的过切校核：每个工位用**各自的**毛坯包络与刃径判。[STABLE]
 * @param[in]  part     分区号（>= 0）。
 * @param[in]  tp       刀路（工件系；工位边界由其中的 `XN_LINK_STATION` 标记给出）。
 * @param[in]  stations 逐工位输入数组（长度 = 工位数）。
 * @param[in]  nStations 数组长度（>= 0）。
 * @param[out] out      逐工位结果数组（**可空** = 只取汇总）。
 * @param[in]  outCap   `out` 的容量（条）。
 * @param[out] hits     命中数组（**可空** = 不取命中明细）。
 * @param[in]  capHits  `hits` 的容量（条）。
 * @param[out] rep      汇总报告（**可空**）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符、`stations[k].station` 与工位号
 *         不匹配、工位数与刀路里的工位标记数不符、`outCap` 不足、容量与缓冲自相
 *         矛盾，或**切削类** Move 的刀尖坐标非有限。
 * @retval XN_WRONG_PARTITION 某工位的刀具句柄属其它分区。
 * @retval XN_OOM 工位上下文的内存分配失败（**如实上报**，不静默降级）。
 * @retval XN_SIM_GOUGE_FOUND 检出过切（**检查成功** ⇒ 按 `rep->nGouge` 决策，**不是
 *         失败**；与 `XnSim_CheckGougeEx` 同款口径）。
 * @note **旧入口 `XnSim_CheckGougeEx` 一个字节未改**（仍是"一份包络/一把刀"的单工位
 *       用法）⇒ 本入口是**追加**，不是替换。
 * @note **覆盖位语义（D-156 登记的「全检语义」）**：只有**每个工位段都判过**
 *       （每个 `out[i].judged == 1`）才置 `XN_CLASHCOV_GOUGE_STOCK`；否则**不置位**
 *       ⇒ 调用方**不得**把"没有命中"读成"没切坏"（D-18）。
 * @note **工位边界**：由 IR 里的 `XN_LINK_STATION` 标记给出 ⇒ 工位号 = 标记出现序
 *       （0 起）⇒ **n 个标记 = n 个工位** ⇒ `nStations` **必须**等于刀路里的标记数
 *       （否则 `XN_BAD_PARAM`）。**第一个标记之前的那段刀位归第 0 工位**（L8 给那一段
 *       的工位号**标签**是 −1，**归属**归第 0 工位）⇒ 刀路里的**每一条**切削 Move
 *       都**有且只有一个**主人 ⇒ "全检"**不会**留下**没判**的刀位。
 * @note **工位与输入的对应**：`stations[k].station` **必须**恰好等于第 k 个工位的
 *       工位号（**按数组下标**对应）⇒ 不一致 ⇒ `XN_BAD_PARAM`（**不裁剪、不投影、
 *       不静默忽略**）。
 * @note **缺资料 ⇒ 该工位不判**：`stock == NULL` 或 `tool == XN_HANDLE_NULL` ⇒ 该
 *       工位 `judged = 0`、**不判**、**不借用**邻工位的包络 ⇒ 汇总覆盖位**不置位**
 *       且 `rep->nSkipped` **+1**（**项**，不是工位数；**归因不可得**）⇒ **其它工位
 *       照判**（不因一个工位缺资料就整体不判）。
 * @note **`opts` 本入口不收**（与派工单给的签名**一处**差异，**已如实报出**）：过切
 *       判据是**纯算术**（毛坯包络 + 刃径）⇒ 仿真选项**一律不参与** ⇒ 收它**必然
 *       从不读** ⇒ `tools/deadopts.py` 判红（`(void)opts;` **不算读**）+ 指针形参
 *       让 `tools/structfloat.py` 要求登记 `tools/structfloat-audit.txt`（**不在本组
 *       路权**）⇒ 两条门禁同时要求"**不收** `opts`"⇒ 取"**不收**"。
 * @note **命中缓冲以本入口的 `hits` / `capHits` 形参为准**（**权威**；旧入口那套"**借用
 *       视图**"（指向 `opts->hits`）口径**只属于** `XnSim_CheckGougeEx`）；`capHits` 不足
 *       ⇒ **截断** + `rep->fault = XN_SIM_MEMORY`（**返回码仍是成功**，与旧入口同款口径）
 *       ⇒ 命中数与 `maxGouge` **只覆盖已写入**的条目（⇒ `rep->nGouge` **等于**各工位
 *       `nGouge` 之和）。
 * @note **逐工位结果数组**：`out` **由本入口写入**（含 `out[i].structSize`）⇒ 调用方
 *       **无须预置**；`outCap < nStations` ⇒ `XN_BAD_PARAM`（**不截断**：截断会让调用方
 *       看不到"哪些工位判过"⇒ 覆盖位语义被架空；且本入口签名**没有**可写"需求数"的
 *       出参 ⇒ 不用 `XN_OVERFLOW`）。
 * @note **`opts` 本入口不读**：过切判据是**纯算术**（毛坯包络 + 刃径）⇒ 仿真选项
 *       （体素分辨率 / 刀柄检查 / 并行档 / 进给倍率）**一律不参与** ⇒ `opts` 形参
 *       **保留**（与同族入口对称；未来接入新选项时用）。
 * @note **`nSkipped` 的口径**：恒含**"刀刃是否越出工件成品面"那一类**（XK 的 B-Rep
 *       包含判定未接通 ⇒ 未执行）这 **1** 项（与 `XnSim_CheckGougeEx` 同款）⇒ **另**加
 *       每个**未判**工位 **1** 项；刀路**无工位标记**时**另**加 **1** 项（逐工位校核
 *       **未执行**）。
 * @note **零标记（单工位刀路）⇒ 无工位可判** ⇒ 覆盖位**不置位**（"没判"绝不读成
 *       "干净"）⇒ 单工位刀路请用 `XnSim_CheckGougeEx`。
 * @note **失败路径不改写调用方出参**：`rep` / `hits` / `out` **逐字节未改写**（所有
 *       校验置于任何落笔之前；判定遍**不再失败** ⇒ 无半写）。
 */
XnStatus XnSim_CheckGougeStations(int32_t part, const XnToolpath* tp,
                                  const XnGougeStation* stations, int32_t nStations,
                                  XnGougeStationResult* out, int32_t outCap,
                                  XnSimHit* hits, int32_t capHits, XnSimReport* rep)
{
    // ── 守卫（**全部置于任何落笔之前** ⇒ 失败路径 rep / hits / out 逐字节未改写）──
    if (tp == nullptr) {
        return XN_BAD_PARAM;
    }
    if (rep != nullptr && rep->structSize != static_cast<int32_t>(sizeof(XnSimReport))) {
        return XN_BAD_PARAM;
    }
    if (nStations < 0 || outCap < 0 || capHits < 0) {
        return XN_BAD_PARAM;
    }
    if (stations == nullptr && nStations > 0) {
        return XN_BAD_PARAM;
    }
    if (hits == nullptr && capHits > 0) {
        return XN_BAD_PARAM;   // 容量非零却无缓冲：自相矛盾
    }
    if (hits != nullptr && capHits <= 0) {
        return XN_BAD_PARAM;   // 有缓冲却无容量：截断语义无法判定
    }
    if (out == nullptr && outCap > 0) {
        return XN_BAD_PARAM;   // 容量非零却无缓冲：自相矛盾
    }
    if (out != nullptr && outCap < nStations) {
        return XN_BAD_PARAM;   // 逐工位结果**不可截断**（截断 ⇒ "哪些工位判过"看不见）
    }

    // ── 预检遍 ①：工位标记计数（**不写任何东西**）──────────────────────────
    int32_t nMark = 0;
    XnStatus st = sCountStations(tp, &nMark);
    if (st != XN_OK) {
        return st;   // 尚未落笔 ⇒ rep / hits / out 逐字节未改写
    }
    if (nMark != nStations) {
        // 工位数与刀路里的标记数不符 ⇒ **不裁剪、不投影、不静默忽略**。
        return XN_BAD_PARAM;
    }

    // ── 工位上下文（**临时 Arena**；分配失败**如实报** `XN_OOM`）───────────
    XnArena* owned = nullptr;
    st = XnArena_Create(&owned, nullptr);
    if (st != XN_OK) {
        return st;
    }
    XnGougeStationCtx* ctx = nullptr;
    if (nStations > 0) {
        st = XN_ARENA_NEW(owned, XnGougeStationCtx, nStations, &ctx);
        if (st != XN_OK) {
            XnArena_Destroy(owned);
            return st;   // `XN_OOM`：如实上报，**不静默降级**为"不判"
        }
    }

    // ── 预检遍 ②：逐工位输入的校验与取数（**不写调用方出参**）──────────────
    st = sPrepareStations(part, stations, nStations, ctx);
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return st;   // 尚未落笔 ⇒ rep / hits / out 逐字节未改写
    }

    // ── 判定遍（**此后不再失败** ⇒ 命中缓冲不会被半写）────────────────────
    XnGougeStationsOutcome oc;
    st = sJudgeStations(tp, ctx, nStations, hits, capHits, &oc);
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return st;   // 不可达（判定遍不再失败）⇒ 仍按"失败不改写出参"处置
    }

    // ── 交付：逐工位结果（成功路径一次性写全）────────────────────────────
    if (out != nullptr) {
        for (int32_t k = 0; k < nStations; ++k) {
            out[k].structSize = static_cast<int32_t>(sizeof(XnGougeStationResult));
            out[k].station = k;
            out[k].judged = ctx[k].judged;
            out[k].nGouge = ctx[k].nGouge;
            out[k].maxGouge = ctx[k].maxGouge;
        }
    }
    // ── 交付：汇总报告（成功路径一次性写全）──────────────────────────────
    if (rep != nullptr) {
        sInitReport(rep);
        rep->nHits = oc.nWritten;
        rep->nGouge = oc.nWritten;      // **等于**各工位 `nGouge` 之和
        rep->maxGouge = oc.maxDepth;
        if (nStations > 0 && oc.nUnjudged == 0) {
            // **每个工位段都判过** ⇒ 覆盖位**可兑现**（D-18：被置位 ⟺ 确实执行过）。
            rep->coverage = XN_CLASHCOV_GOUGE_STOCK;
        }
        rep->nSkipped = 1;              // "工件成品面"那一类**始终未判定**（同旧入口）
        rep->nSkipped += oc.nUnjudged;  // 缺包络或缺刀的工位（**逐工位各 1 项**）
        if (nStations == 0) {
            rep->nSkipped += 1;        // 刀路**无工位标记** ⇒ 逐工位校核**未执行**
        }
        if (oc.truncated != 0) {
            rep->fault = XN_SIM_MEMORY;  // 截断留痕（**返回码仍是成功**）
        }
    }
    XnArena_Destroy(owned);
    if (oc.nTotal > 0) {
        return XN_SIM_GOUGE_FOUND;   // **命中不是失败**（全局铁律）
    }
    return XN_OK;
}

/**
 * @brief 仅做碰撞检测（刀柄 / 主轴头 / 夹具）。[STABLE]
 * @param[in]  part    所属分区号。
 * @param[in]  mach    机床句柄（必填）。
 * @param[in]  tp      刀路（只读）。
 * @param[in]  fixture 夹具句柄（0 = 不检查夹具）。
 * @param[in]  opts    仿真选项（`hits` / `capHits` 生效）。
 * @param[out] hits    接收命中记录数组（可空）。
 * @param[out] nHits   接收命中数（可空）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符或 `mach` 为空。
 * @retval XN_NOT_IMPLEMENTED 几何后端不可用——**门面级选项缺注入点**：
 *         `XnSimOpts` 无 `backend` / `tool` 字段（见文件头缺口 ①），
 *         而 `XnSimClashOpts` 有 ⇒ 门面无法把求交后端交给碰撞模块。
 * @note **本入口的可用形态是 `XnSimClash_Check`**（`Clash.h` / `Clash.cpp`）：
 *       它接受 `XnSimClashOpts`（含 `backend` / `tool` / `head` / 段范围），
 *       能真实执行逐 Move 的组件求交、覆盖披露与漏检边界计数。
 */
XnStatus XnSim_CheckClash(int32_t part, XnHandle mach, const XnToolpath* tp,
                          XnHandle fixture, const XnSimOpts* opts,
                          XnSimHit* hits, int32_t* nHits)
{
    if (tp == nullptr || mach == XN_HANDLE_NULL) {
        return XN_BAD_PARAM;
    }
    const XnStatus stHits = sCheckHitsBuffer(opts);
    if (stHits != XN_OK) {
        return stHits;
    }
    if (mach != XN_HANDLE_NULL && XN_HANDLE_PARTITION(mach) != part) {
        return XN_WRONG_PARTITION;
    }
    (void)fixture;
    (void)hits;
    (void)nHits;
    return XN_NOT_IMPLEMENTED;
}
