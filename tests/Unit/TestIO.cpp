/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestIO.cpp
 *  模块:   tests / Unit（L2 单元层）/ io（L12 数据交换）
 *  职责:   对 src/IO/ 的容器编解码、损坏分级与失败契约做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层的第一判据是"坏文件必须被拒"**：工程文件与归档是**跨进程、跨版本**
 *      的交换产物，一个被静默接受的坏文件意味着"上机时才发现程序不对"——那时
 *      责任已经无法归因。故本用例把损坏分级逐条钉住：
 *
 *      ① **分级精确**：魔数不符 ⇒ `XN_IO_FAULT`（不是本容器文件）；头部 CRC 不符
 *         ⇒ `XN_IO_CRC`；某段载荷被改 ⇒ `XN_IO_CRC` 且**坏段下标可定位**
 *         （`XnFormatView.badSection`）；截断 ⇒ `XN_IO_FAULT`；主版本不同 ⇒
 *         `XN_IO_VERSION`。**分级错误会让宿主做出错误决策**（例如把"文件损坏"
 *         当成"版本太老"去降级读）。
 *      ② **溢出写需求数**：`XN_OVERFLOW` 是两段式失败契约里**唯一**允许写计数的
 *         出口，且必须写**需求数**（本用例断言"容量 1 ⇒ 需求数 2"）。
 *      ③ **失败不改写调用方出参**：除 `XN_OVERFLOW` 外的一切失败**不得**写计数
 *         与缓冲——写 0 与"本来就没有"不可区分。本用例对每条失败路径都先埋哨兵。
 *      ④ **分配前中止**：安全上限在**分配之前**判定（ADR-11）。一个声明 2 GiB
 *         而实际只有几十字节的文件不得让引擎先申请内存再失败。本用例用
 *         `XnArena_Bytes` 观察"失败后 Arena 用量不变"。
 *      ⑤ **确定性**：同一输入两次序列化 ⇒ **逐字节相同**（无时间戳、无地址依赖）。
 *
 *      **序列化纪律**（ADR-11）：显式小端 + 8 字节对齐 + 逐字段编解码 +
 *      IEEE-754 binary64 + 三级 CRC（头部 / 段 / 内容区）+ 禁整块 memcpy 宿主
 *      结构体。本用例**按字节核对**这些纪律（魔数偏移、段表位置、段偏移对齐、
 *      小端字节序），而不是"解析回来相等就算过"——后者无法发现"两端都错"的
 *      一致性错误。
 *
 *      **契约缺口（现象 → 依据 → 处置 → 待裁）**：
 *      ① 现象——`XnFormat_View` 的 `badSection` 只在**头部 CRC 通过后**才有意义；
 *         头部本身损坏时无法给出段级定位（段表也在头部之后，不可信）。
 *         依据——`XN/IO/XNFormat.h` 的 `XnFormatView.badSection` 契约与
 *         `src/IO/XNFormat.cpp` 的校验次序（魔数 → 头 CRC → 版本 → 长度 → 段表）。
 *         处置——**遵契约**：本用例对"头部损坏"只断言错误码，对"段损坏"才断言
 *         段级定位。
 *         待裁——是否需要为头部损坏提供更细的定位（如"魔数错 / 版本错"分列）。
 *      ⑥ **"`<= 0` = 引擎默认"这条限额契约必须可观察**（rev2 补）：冻结头
 *         `CL.h:177-178` 与 `XNFormat.h:183-191` 明写"`<= 0` = 引擎默认"，
 *         `XNFormat.h:183` 另有"宿主可收紧、**不可放宽到超过引擎默认**"的夹取
 *         条款。契约若只存在于注释里，宿主按文档传 0 就会**立刻拿到限额错误**
 *         而不是走默认路径。故本用例把这两条**钉成可观察的行为**：
 *         ① 传 0 ⇒ **走默认路径**（1 段容器建得出来、CL 导出/导入成功）；
 *         ② 传 0 ≠ "上限为 0"（否则 1 段容器会被拒）；
 *         ③ 夹取可观察（宿主要 5000 段 > 引擎默认 4096 ⇒ 4097 段仍被拒）；
 *         ④ 归一化**不得就地改写调用方的 `XnClOpts`**（入参不可改写）。
 *      ⑦ **"宿主可收紧"这条契约必须可观察**（rev3 补）：`XNFormat.h:183-191`
 *         承诺六个上限字段"宿主可收紧"，而 rev2 的实现只兑现了一半——
 *         `Archive.cpp` 的归一化漏了 `maxRecords` / `maxDepth` /
 *         `maxStringBytes`（宿主的收紧被静默忽略）；`Project.cpp` 的字符串
 *         比较点吃**本地常量**（宿主的收紧算出来了却不吃）；`CL.cpp` 的
 *         **文本导入**根本不施加 `maxBytes`（`CL.h:177` 明写该字段覆盖
 *         "导出结果 / **输入数据**"）。本用例把三条**钉成可观察**的行为：
 *         宿主收紧 ⇒ 必须被拒（且**不改写调用方出参**、**不改写入参**），
 *         而**宽松**上限 ⇒ 结果与默认路径**逐字节相同**（合法路径逐位不变）。
 *      ⑧ **工程文件的"往返不变式"与"超限不是损坏"**（rev4 补，W74 裁决①②）：
 *         ① **往返不变式**：**引擎写出的文件，引擎必然读得回来**。此前写端
 *            **不施加** `maxStringBytes`（`BinStr` 只写长度不判上限）⇒ 宿主
 *            收紧到 8 之后**仍可写出一个自己读不回来的工程文件**（写成功 ⇒
 *            读端失败）——那是**自相矛盾**的状态，不是"保护"。本用例把两条
 *            都钉成可观察：写端**拒写**（出参哨兵未改写 + 入参未改写）与
 *            收紧后**放行**的串**读得回来**（逐字节相同）。
 *         ② **超限报 `XN_IO_LIMIT`**：**超限不是文件损坏**——宿主收紧了自己
 *            配的上限却被告知"文件损坏"会**误诊**。记录层读函数是**内部**
 *            函数 ⇒ 内部可区分"超限"与"格式错"，公共入口把"超限"映射成
 *            `XN_IO_LIMIT`，**其余解析失败仍逐字保持 `XN_IO_MALFORMED`**。
 *      ⑨ **三个容差的非有限拒绝**（rev6，W97 第三类浮点入参审计）：`meta.chordTol`
 *         / `meta.surfTol` / `meta.geomTol` 是**冻结头里的可写字段** ⇒ 调用方能
 *         在写盘前把它们改成 `NaN` / `±Inf`，而写端 `WriteMeta` **原样写入** ⇒
 *         非有限容差被**持久化**进"工艺资产的交付物"、读端再**原样读回** ⇒ 一颗
 *         "打开时才炸"的雷 ⇒ 校验入口与写入口**各自**拒（非有限 ⇒ `XN_BAD_PARAM`，
 *         **只报错、绝不修正**；拒绝**早于任何分配与落笔** ⇒ 出参**逐字节未改写**
 *         + Arena **未分配**）。**反向判据**：`0` 与负值是**合法**容差 ⇒ 不得
 *         被拒（防过度校验 ⇒ 防误拒合法调用方）。
 *      ⑩ **归档两入口的 `limits` 参数**（rev7，0.2.0 清单第 3 项）：`XnArchive_
 *         AskMarks` / `XnArchive_ReplayToMark` 增 `limits`（**可空 = 引擎默认**）
 *         ⇒ 宿主**可收紧**（收紧 ⇒ `XN_IO_LIMIT`、出参未改写、入参未被就地改写）
 *         / **不可放宽**（超过引擎默认 ⇒ 被夹 ⇒ 与默认路径**逐位相同**）。
 *      ⑪ **读回路径的非有限拒绝**（rev7，0.2.0 清单第 10 项前半）：机床 / 刀具 /
 *         工序三族的浮点承载此前**只搬运不判定** ⇒ 外来工程文件里的非有限浮点会
 *         **原样进引擎**（零告警）；而建机期 / 建刀期的守卫**不支配**读回路径
 *         ⇒ 读端必须**自守**：非有限 ⇒ **`XN_BAD_PARAM`**、**只报错不修正**、
 *         **出参逐字节未改写**。**反向判据**：`0` / 负数等**合法值域**⇒ **不得
 *         被拒**。（rev8：原"装夹族带 `NaN` 不得被拒"一条**已随 ⑫ 过期**——装夹
 *         族自 rev8 起**也判**。）
 *      ⑫ **写端对称 + 装夹族并入**（rev8，0.2.0 清单第 10 项后半，W106）：W100 已
 *         让**读回路径**拒非有限，但**写端仍原样写出** ⇒ 引擎能写出"**自己读不
 *         回来**"的工程文件 ⇒ **写成功却读失败**的**自相矛盾**状态仍在。
 *         ⇒ 同一判据（位级 `IsFiniteF64`，与读回路径**同口径**）搬到**校验入口**
 *         `XnProject_Validate`；`XnProject_Write` 写盘前**必先**调它 ⇒ **写端自动
 *         对称**。本用例把三条钉成可观察：① **四族**（机床 / 刀具 / 工序 /
 *         **装夹**）各取若干承载置 `NaN` / `±Inf` ⇒ 校验入口与写入口**各自**报
 *         **`XN_BAD_PARAM`**（与读回路径**同码**）、`diag` 与出参**逐字节未改写**、
 *         Arena **未分配**；② **反向判据**：`0` / 负值 ⇒ **不拒**；③ **合法路径
 *         逐位不变**（D-93）。
 *         ⇒ **写端拒写 ⇒ 引擎再也造不出"坏文件"** ⇒ 读回路径的覆盖改由**字节
 *         补丁**造"**外来**"坏文件（写一条合法工程 ⇒ 解析容器 ⇒ 在**段载荷**里
 *         把一个 `double` 的字节就地改成 `NaN` ⇒ 用 `XnFormat_Build` **重算段 CRC
 *         与头 CRC**）⇒ 读端仍必须拒，且 `out->project` **逐字节未改写**。
 *         ⇒ **两族各做一份**外来文件（机床族 / 装夹族）：读端按段序解码 ⇒ 同一
 *         份文件里两族都坏时**先坏的那族**先被拒 ⇒ 后一族**测不到**。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Mem,Status}.h、
 *           XN/IO/{Archive,CL,Project,XNFormat}.h、XN/Motion/Toolpath.h
 *  导出:   用例 Unit.IoFormatContainer、Unit.IoFormatScalars、
 *          Unit.IoFormatFailurePaths、Unit.IoArchiveMarks
 *  不变量: 小端 + 8 字节对齐 + 三级 CRC；损坏分级精确；失败不改写出参；
 *          溢出写需求数；两次序列化逐字节相同；
 *          **写端与读端用同一份 `maxStringBytes`**（写端放行 ⇒ 读端放行）；
 *          **字符串超限 ⇒ `XN_IO_LIMIT`**，其余解析失败 ⇒ `XN_IO_MALFORMED`
 *  线程:   单线程（测试工具；每个用例自建 Arena，用例间互不依赖）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev11 W245（M4）：★ **CL 二进制形态的枚举值域回归**——
 *                    ① ⑬-c 改喂**合法但不同**的 kind（`XN_MOVE_ARC`）：改前喂的是
 *                    **越界** kind（99），而改后**记录读端先拒**（`src/IO/CL.cpp`
 *                    rev9）⇒ 等价性路径**不再**把越界块判成「可解析」⇒ 原断言
 *                    （「越界 ⇒ 逐字段不等」）已**失效**，改后仍覆盖 `SameMove`
 *                    的「首个不等字段」定位，且 `diff.left` / `diff.right` 里
 *                    **不再**带越界枚举对象（改前那句「不得直接读
 *                    `diff.left.kind`」的告警随之作废）；
 *                    ② **新增 ⑬-d**（M4 的**判别性**回归）：越界的外部字节 ⇒
 *                    导入路径报 `XN_IO_MALFORMED` ＋ 内容通道未交出（**与改前
 *                    逐位一致**）＋ **等价性路径报 `XN_IO_MALFORMED`**（改前
 *                    判成「可解析」、自比时判 `equal = 1` ⇒ **改前必红**）。
 *      2026-10-22  rev10 W232（性能债 N-05 的主修法）：重复 id 校验由 O(n²) 改
 *                    O(n) ⇒ **报出的重复下标是宿主可见的诊断内容** ⇒ 在既有用例
 *                    `Unit.IoFormatFailurePaths` 内新增 ⑮ 段，把"**报出的重复下标
 *                    逐位不变**（同一个重复项、顺序不变、仍报最早的那个）"钉成
 *                    契约：⑮-1 工序族的两组退化输入（ids = {5,7,7,5} ⇒ 报 **0**；
 *                    ids = {1,2,3,2} ⇒ 报 **1**，**不是** 2/3）；⑮-2 刀路族的两组
 *                    退化输入（`operationId` = {10,20,10,20} ⇒ 报 **0**；
 *                    = {30,40,40,50} ⇒ 报 **1**）；⑮-3 **确定性（P6）**：同一输入
 *                    两次跑 ⇒ `diag` **逐位相同**；⑮-4 **失败路径**：写端**不改写
 *                    调用方出参**、**不分配调用方的 Arena**（重复扫描的暂存表自带
 *                    **私有** Arena ⇒ 调用方的 Arena 逐字节不变）。**未新增 `XN_TEST`
 *                    名、未新建测试文件、未改 `TestMain.cpp`。**
 *      2026-10-20  rev9  W109（D-149）：文本 CL 的 `link` **新增名字值** `STATION`
 *                    （换面标记贯通）——`XN_LINK_STATION = 5` 已由 W105 冻结进
 *                    `Toolpath.h`（**既有值 0..4 一个未动**）⇒ 文本 CL 的**名字表**与
 *                    `ValidateMove` 的 **`link` 值域白名单**必须**同时**认识它，否则
 *                    带工位标记的 Move **导不进来**（文本读端按名字查值 ⇒ 查不到 ⇒
 *                    报畸形）。在既有用例 `Unit.IoFormatFailurePaths` 内新增 ⑭ 段：
 *                    ⑭-1 **手写黄金**（按 `CL.h:82-85` 的键序与 `%.17g` 规则逐字节
 *                    手写，**不依赖**被测代码的编码器 ⇒ 不自证）⇒ 导出文本**逐字节
 *                    等于**黄金 ⇒ **既有 5 个 link 值的字节一个未变**；⑭-2 **旧文件
 *                    兼容**（那份黄金就是一份**既有 CL 文件** ⇒ 导入成功 ⇒ 再导出
 *                    **逐字节相同**）；⑭-3 **往返**（`link=STATION` 确实出现在文本里
 *                    ⇒ 读回 `link` **逐位**相等；既有 5 个值同样逐位相等；文本里
 *                    `link=` 的名字**按序**等于 6 个期望名 ⇒ **下标未移位**）；
 *                    ⑭-4 **值域外仍被拒**（`link` = 6 / 99 ⇒ `XN_IO_MALFORMED` +
 *                    内容通道未交出 ⇒ 追加一个合法值**没有**放宽白名单；**改字节**
 *                    注入，不写 `= 6`——把越界的整数转成枚举本身就是第二处 UB）；
 *                    ⑭-5 **二进制 CL 往返**（link 以 u32 原始值承载 ⇒ 该路径**不需
 *                    改实现** ⇒ `link` **逐位**相等）。**未新增用例名**（用例声明清单
 *                    在 `tests/Framework/TestMain.cpp`，不在本组独占范围）。
 *      2026-10-20  rev8  0.2.0 清单第 10 项（后半）：并入**写端对称**与**装夹族
 *                    并入**的判别性断言（说明段 ⑫）——在既有用例
 *                    `Unit.IoFormatFailurePaths` 内：① ⑪-b-10 的"写端写得出坏
 *                    文件"改为"**写端拒写**"（`XN_BAD_PARAM` + 出参逐字节未改写 +
 *                    Arena 未分配）；② 新增 ⑪-b-11（四族 × 承载 × {`NaN`, `+Inf`,
 *                    `-Inf`} ⇒ 校验入口与写入口**各自**报 `XN_BAD_PARAM`、`diag`
 *                    与出参**逐字节未改写**、Arena 未分配；反向判据 `0` / 负值不拒；
 *                    合法路径逐位不变）；③ 新增 ⑪-b-12（**字节补丁**造两条"外来"
 *                    坏文件 ⇒ 读端仍拒且 `out->project` 逐字节未改写——**写端拒写
 *                    后读回路径的覆盖不丢**）；④ ⑪-b-10 的"装夹族带 `NaN` 不得
 *                    被拒"一条**改写**为"**也被拒**"（装夹族自 rev8 起并入）。
 *                    **未新增用例名**（用例声明清单在 `tests/Framework/TestMain.cpp`，
 *                    不在本组独占范围）。
 *      2026-10-20  rev7  0.2.0 清单第 3 项 + 第 10 项（前半）：并入**归档两入口的
 *                    `limits` 参数**（说明段 ⑩）与**读回路径的非有限拒绝**（说明段
 *                    ⑪）的判别性断言——前者：收紧 ⇒ `XN_IO_LIMIT` + 出参未改写 +
 *                    入参未被就地改写，放宽 ⇒ 被夹到引擎默认 ⇒ 与默认路径**逐位
 *                    相同**；后者：机床 / 刀具 / 工序三族 × 十个浮点承载 ×
 *                    {`NaN`, `+Inf`, `-Inf`} ⇒ 读端报 **`XN_BAD_PARAM`**、
 *                    `out->project` **逐字节未改写**，另含**反向判据**（装夹族
 *                    （本波不判）带 `NaN` ⇒ 不拒；`0` / 负数等合法值域 ⇒ 不拒）。
 *                    **未新增用例名**（用例声明清单在 `tests/Framework/TestMain.cpp`，
 *                    不在本组独占范围）。
 *      2026-10-20  rev6  W97（第三类浮点入参审计）：并入**三个容差的非有限拒绝**
 *                    的判别性断言（说明段 ⑨）——在既有用例
 *                    `Unit.IoFormatFailurePaths` 内新增 ⑪-b-9：三个容差 ×
 *                    {`NaN`, `+Inf`, `-Inf`} ⇒ 校验入口与写入口**各自**报
 *                    `XN_BAD_PARAM`、出参**逐字节未改写**、Arena **未分配**；
 *                    另含**反向判据**（`0` / 负值 / 正常值仍合法 ⇒ 不误拒）。
 *                    **未新增用例名**（用例声明清单在 `tests/Framework/TestMain.cpp`，
 *                    不在本组独占范围）。
 *      2026-10-20  rev5  W83：并入 **CL 枚举字段越界**的**判别性断言**（D-109 ③）
 *                    ——在既有用例 `Unit.IoFormatFailurePaths` 内新增 ⑬：CL 二进制
 *                    形态的记录是**定长字节** ⇒ **改字节**（**不写 `= 99`**——把越界
 *                    的整数转成枚举**本身就是第二处 UB**）注入越界值 ⇒ 六个枚举
 *                    字段（`kind` / `speedMode` / `arcPlane` / `arcSense` / `comp` /
 *                    `link`）逐一越界 ⇒ `XN_IO_MALFORMED`（**既有错误码，未变**）+
 *                    定位通道给出下标与偏移 + **内容通道未交出**（`toolpath` /
 *                    `data` / `text` 仍为空）；另含等价性路径（`SameMove` 的枚举
 *                    比较 ⇒ 首个不等字段 = `XN_CLFIELD_KIND`）与合法路径基线。
 *                    **未新增用例名**（用例声明清单在 `tests/Framework/TestMain.cpp`）。
 *      2026-10-20  rev4  W74 裁决①②：并入**工程文件往返不变式**与**超限错误码**
 *                    的判别性断言（说明段 ⑧）——在既有用例
 *                    `Unit.IoFormatFailurePaths` 内改写 ⑪-b-2（超长串的错误码
 *                    由 `XN_IO_MALFORMED` 改为 **`XN_IO_LIMIT`**；**pristine 树
 *                    此处红**）并新增 ⑪-b-3（写端**拒写** ⇒ 不存在"写得进读
 *                    不回"的文件；**pristine 树此处红**）/ ⑪-b-4（收紧后放行的
 *                    串**读得回来**）/ ⑪-b-5（默认与宽松上限写出的字节**完全
 *                    相同** ⇒ 合法路径逐位不变）——**未新增用例名**（用例声明
 *                    清单在 `tests/Framework/TestMain.cpp`，不在本组独占范围）。
 *      2026-10-20  rev3  补"宿主可收紧"三条缺口的回归覆盖（说明段 ⑦）：在既有
 *                    用例 `Unit.IoFormatFailurePaths` 内新增 ⑪（归档
 *                    `maxRecords` / 工程文件 `maxStringBytes` / CL 文本导入
 *                    `maxBytes` 三条收紧路径：必须被拒 + 出参哨兵未改写 +
 *                    入参未被就地改写）与 ⑫（**宽松**上限 ⇒ 与默认路径
 *                    **逐字节相同**）两节——**未新增用例名**（用例声明清单在
 *                    `tests/Framework/TestMain.cpp`，不在本组独占范围）。
 *      2026-10-20  rev2  补"`<= 0` = 引擎默认"限额契约的回归覆盖（说明段 ⑥）：
 *                    在既有用例 `Unit.IoFormatFailurePaths` 内新增 ⑨（CL 侧：文本/
 *                    二进制的导出、导入、等价性比对）与 ⑩（XNFormat 侧：默认值与
 *                    夹取）两节——**未新增用例名**（用例声明清单在
 *                    `tests/Framework/TestMain.cpp`，不在本组独占范围；且"限额契约
 *                    兑现"属失败契约，与本用例同名同题）。
 *      2026-10-20  rev1  初版（W31 测试组：L12 数据交换覆盖）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/IO/Archive.h"
#include "XN/IO/CL.h"
#include "XN/IO/Project.h"
#include "XN/IO/XNFormat.h"
#include "XN/Motion/Toolpath.h"

#include <limits>
#include <stddef.h>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 写小端 16 位（**测试自带的编码器**：不依赖被测代码的内部工具）。
void PutLe16(uint8_t* p, uint16_t v)
{
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

/// 写小端 32 位。
void PutLe32(uint8_t* p, uint32_t v)
{
    for (int32_t i = 0; i < 4; ++i) {
        p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

/// 写小端 64 位。
void PutLe64(uint8_t* p, uint64_t v)
{
    for (int32_t i = 0; i < 8; ++i) {
        p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

/// 读小端 32 位（测试自带）。
uint32_t GetLe32(const uint8_t* p)
{
    uint32_t v = 0;
    for (int32_t i = 0; i < 4; ++i) {
        v |= static_cast<uint32_t>(p[i]) << (8 * i);
    }
    return v;
}

/// 造一段确定性载荷（内容固定 ⇒ CRC 固定）。
///
/// @param[out] buf  接收载荷字节（容量须 >= 16）。
/// @return 载荷字节数。
int32_t MakePayload(uint8_t* buf, int32_t n)
{
    for (int32_t i = 0; i < n; ++i) {
        buf[i] = static_cast<uint8_t>((i * 7 + 3) & 0xFF);
    }
    return n;
}

/// 容器内的段标签（与 `src/IO/Archive.cpp` 的 `kTagArchMeta` / `kTagPayload` 对应）。
constexpr uint32_t kTagArchMeta = 0x4D484341u;   ///< "ARCHM"（小端读）
constexpr uint32_t kTagPayload  = 0x444C4150u;   ///< "PAYLD"（小端读）

/// 工程文件的段标签（**与 `src/IO/Project.cpp` 的 `TagFromName` 同规则**：每字符
/// 6 bit，`A`..`Z` → 1..26，**首字符在低位**；5 字符占 30 bit ⇒ 可逆、无碰撞）。
constexpr uint32_t ProjectTag(const char* name)
{
    uint32_t tag = 0;
    for (int32_t i = 0; i < 5; ++i) {
        const char ch = name[i];
        const uint32_t v = (ch >= 'A' && ch <= 'Z')
                               ? static_cast<uint32_t>(ch - 'A' + 1)
                               : 0u;
        tag |= v << (6 * i);
    }
    return tag;
}

/// 写小端 64 位**实数**（IEEE-754 binary64 的字节序）。
void PutLeF64(uint8_t* p, double v)
{
    uint64_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    PutLe64(p, bits);
}

/// 在字节流里找**小端实数**的字节模式（**测试自带的探针**：不依赖被测代码的内部
/// 布局 ⇒ 字节级定位）。
///
/// @param[in] p   字节流。
/// @param[in] n   字节数。
/// @param[in] v   目标实数。
/// @return 首个匹配的下标；-1 = 未找到。
int64_t FindLeF64(const uint8_t* p, int64_t n, double v)
{
    uint8_t pat[8];
    PutLeF64(pat, v);
    for (int64_t i = 0; i + 8 <= n; ++i) {
        if (memcmp(p + i, pat, 8) == 0) {
            return i;
        }
    }
    return -1;
}

/// 校验入口报出的**全部**诊断量（逐位快照；消息文本拷进自带缓冲 ⇒ 可逐位比对）。
typedef struct XnDiagSnapshot {
    XnStatus status;   ///< 校验入口返回的状态码
    int32_t fault;     ///< 故障分类（`XN_IOFAULT_*`）
    int64_t objectId;  ///< 报出的对象 id
    int32_t index;     ///< 报出的记录下标
    char message[128]; ///< 报出的消息文本（**逐位**）
} XnDiagSnapshot;

/// 跑一次校验并取回**全部**诊断量（逐位快照）。
XnDiagSnapshot SnapshotValidate(const XnProject* proj, const XnFormatLimits* lim)
{
    XnProjectDiag d;
    memset(&d, 0, sizeof(d));
    d.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
    XnDiagSnapshot s;
    memset(&s, 0, sizeof(s));
    s.status = XnProject_Validate(proj, lim, &d);
    s.fault = static_cast<int32_t>(d.fault);
    s.objectId = d.objectId;
    s.index = d.index;
    if (d.message != nullptr) {
        int32_t k = 0;
        while (d.message[k] != '\0' && k < static_cast<int32_t>(sizeof(s.message)) - 1) {
            s.message[k] = d.message[k];
            ++k;
        }
        s.message[k] = '\0';
    }
    return s;
}

/// FNV-1a 64（**测试自带**：钉住"工程文件逐字节不变"；不依赖被测代码的内部工具）。
uint64_t Fnv1a64(const void* data, int64_t n)
{
    const uint8_t* p = static_cast<const uint8_t*>(data);
    uint64_t h = 14695981039346656037ULL;
    for (int64_t i = 0; i < n; ++i) {
        h ^= static_cast<uint64_t>(p[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

/// ⑯-5 钉住的**工程文件**指纹（**取自改前实现**：W235 只改校验的**内部成本**，
/// 写出的字节**逐字节不变** ⇒ 字节数与哈希一并钉住）。
constexpr int64_t kRefFileBytes = 2020;          ///< 写出的工程文件字节数（**改前实现实测**）
constexpr int64_t kRefFileHashLo = 3471530704;   ///< FNV-1a 64 低 32 位（**改前实现实测**）
constexpr int64_t kRefFileHashHi = 3419870830;   ///< FNV-1a 64 高 32 位（**改前实现实测**）

/// ⑯ 段的**基准工程**：一机一刀一装夹一组两工序两刀路（引用**全部闭合** ⇒ 校验必过）。
typedef struct XnRefBase {
    XnProjectMeta meta;        ///< 元信息
    XnProjectMachine machine;  ///< 机床
    XnProjectTool tool;        ///< 刀具
    XnProjectSetup setup;      ///< 装夹
    XnProjectGroup group;      ///< 工序组
    XnProjectOperation ops[2]; ///< 工序（两个）
    XnProjectPath paths[2];    ///< 刀路（两个）
    XnProject proj;            ///< 组装好的工程
} XnRefBase;

/// 填 ⑯ 段的基准工程（**引用全部闭合** ⇒ 校验必过 ⇒ 任何报错都是被注入的）。
void FillRefBase(XnRefBase* b)
{
    memset(b, 0, sizeof(*b));
    b->meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
    b->meta.versionMajor = 1;
    b->meta.versionMinor = 0;
    b->meta.unit = XN_UNIT_MM;
    b->meta.feedUnit = XN_UNIT_MM_MIN;
    b->meta.strategyVersion = 1;
    b->meta.chordTol = 0.01;
    b->meta.surfTol = 0.01;
    b->meta.geomTol = 0.01;

    b->machine.structSize = static_cast<int32_t>(sizeof(XnProjectMachine));
    b->machine.id = 11;
    b->machine.name = "M1";
    b->machine.chain.nJoints = 3;
    b->machine.chain.kin = XN_KIN_3AXIS;

    b->tool.structSize = static_cast<int32_t>(sizeof(XnProjectTool));
    b->tool.id = 21;
    b->tool.name = "T1";
    b->tool.kind = XN_TOOL_MILL;
    b->tool.geom = XN_GEOM_FLAT;

    b->setup.structSize = static_cast<int32_t>(sizeof(XnProjectSetup));
    b->setup.id = 31;
    b->setup.machineId = 11;
    b->setup.partId = -1;
    b->setup.stockSolidId = -1;
    b->setup.fixtureSolidId = -1;
    b->setup.name = "S1";

    b->group.structSize = static_cast<int32_t>(sizeof(XnProjectGroup));
    b->group.id = 41;
    b->group.setupId = 31;
    b->group.geomSetId = -1;
    b->group.name = "G1";

    for (int32_t i = 0; i < 2; ++i) {
        b->ops[i].structSize = static_cast<int32_t>(sizeof(XnProjectOperation));
        b->ops[i].id = 101 + i;
        b->ops[i].groupId = 41;
        b->ops[i].toolId = 21;
        b->ops[i].number = i + 1;
        b->ops[i].seq = i;
        b->ops[i].enabled = 1;
        b->ops[i].simulated = 0;
        b->ops[i].stockAllow = 0.5;
        b->ops[i].strategyVersion = 1;
        b->ops[i].strategy = "zlevel";
        b->ops[i].comment = nullptr;
        b->ops[i].nParams = 0;
        b->ops[i].params = nullptr;

        b->paths[i].structSize = static_cast<int32_t>(sizeof(XnProjectPath));
        b->paths[i].operationId = 101 + i;
        b->paths[i].nMoves = 0;
        b->paths[i].cl = nullptr;
        b->paths[i].bytes = 0;
        b->paths[i].crc = 0;
    }

    b->proj.structSize = static_cast<int32_t>(sizeof(XnProject));
    b->proj.meta = b->meta;
    b->proj.nMachines = 1;
    b->proj.machines = &b->machine;
    b->proj.nTools = 1;
    b->proj.tools = &b->tool;
    b->proj.nSetups = 1;
    b->proj.setups = &b->setup;
    b->proj.nGroups = 1;
    b->proj.groups = &b->group;
    b->proj.nOperations = 2;
    b->proj.operations = b->ops;
    b->proj.nPaths = 2;
    b->proj.paths = b->paths;
}

} // namespace

// ── L12-① 容器：显式小端 + 8 字节对齐 + 三级 CRC + 往返 + 确定性 ────────────
XN_TEST(Unit, IoFormatContainer)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    uint8_t meta[16];
    uint8_t pay[24];
    MakePayload(meta, 16);
    MakePayload(pay, 24);

    XnFormatSegment segs[2];
    memset(segs, 0, sizeof(segs));
    segs[0].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
    segs[0].tag = kTagArchMeta;
    segs[0].data = meta;
    segs[0].bytes = 16;
    segs[1].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
    segs[1].tag = kTagPayload;
    segs[1].data = pay;
    segs[1].bytes = 24;

    XnBytes container;
    memset(&container, 0, sizeof(container));
    container.structSize = static_cast<int32_t>(sizeof(XnBytes));
    XN_CHECK_STATUS(XnFormat_Build(segs, 2, nullptr, arena, &container));
    XN_REQUIRE_TRUE(container.data != nullptr);
    XN_CHECK_TRUE(container.bytes > 0);

    /* ── ① 显式小端：魔数落在字节 0..4，值即 'X','N','F','M'（小端读）──── */
    XN_CHECK_EQ(GetLe32(container.data), XN_FORMAT_MAGIC);
    XN_CHECK_EQ(container.data[0], static_cast<uint8_t>('X'));
    XN_CHECK_EQ(container.data[1], static_cast<uint8_t>('N'));
    XN_CHECK_EQ(container.data[2], static_cast<uint8_t>('F'));
    XN_CHECK_EQ(container.data[3], static_cast<uint8_t>('M'));

    /* ── ② 头部长度固定 32、段表项 32 字节、段数写入头 ─────────────────── */
    XN_CHECK_EQ(GetLe32(container.data + 8), 32u);
    XN_CHECK_EQ(GetLe32(container.data + 24), 2u);

    /* ── ③ 段表项：标签 / 偏移 / 字节数 / CRC 的字段位置（显式布局）────── */
    const uint8_t* chunk0 = container.data + 32;
    XN_CHECK_EQ(GetLe32(chunk0 + 0), kTagArchMeta);
    XN_CHECK_EQ(GetLe32(chunk0 + 24), XnFormat_Crc32(meta, 16));
    const uint8_t* chunk1 = container.data + 64;
    XN_CHECK_EQ(GetLe32(chunk1 + 0), kTagPayload);
    XN_CHECK_EQ(GetLe32(chunk1 + 24), XnFormat_Crc32(pay, 24));

    /* ── ④ 段偏移 8 字节对齐（跨编译器复现的前提）────────────────────────── */
    const uint64_t off0 = static_cast<uint64_t>(chunk0[8]) |
                          (static_cast<uint64_t>(chunk0[9]) << 8) |
                          (static_cast<uint64_t>(chunk0[10]) << 16) |
                          (static_cast<uint64_t>(chunk0[11]) << 24) |
                          (static_cast<uint64_t>(chunk0[12]) << 32) |
                          (static_cast<uint64_t>(chunk0[13]) << 40) |
                          (static_cast<uint64_t>(chunk0[14]) << 48) |
                          (static_cast<uint64_t>(chunk0[15]) << 56);
    const uint64_t off1 = static_cast<uint64_t>(chunk1[8]) |
                          (static_cast<uint64_t>(chunk1[9]) << 8) |
                          (static_cast<uint64_t>(chunk1[10]) << 16) |
                          (static_cast<uint64_t>(chunk1[11]) << 24) |
                          (static_cast<uint64_t>(chunk1[12]) << 32) |
                          (static_cast<uint64_t>(chunk1[13]) << 40) |
                          (static_cast<uint64_t>(chunk1[14]) << 48) |
                          (static_cast<uint64_t>(chunk1[15]) << 56);
    XN_CHECK_EQ(off0 % 8u, 0u);
    XN_CHECK_EQ(off1 % 8u, 0u);
    XN_CHECK_TRUE(off1 > off0);

    /* ── ⑤ 往返：解析回来的段载荷与原始字节逐字节相同 ─────────────────── */
    XnFormatView view;
    memset(&view, 0, sizeof(view));
    view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
    XN_CHECK_STATUS(XnFormat_Parse(container.data, container.bytes, nullptr, arena, &view));
    XN_CHECK_EQ(view.nSections, 2);
    XN_CHECK_EQ(view.badSection, -1);
    XN_CHECK_EQ(view.header.magic, XN_FORMAT_MAGIC);
    XN_CHECK_EQ(view.header.nSections, 2);

    const uint8_t* sec = nullptr;
    int64_t secBytes = 0;
    XN_CHECK_STATUS(XnFormat_Section(&view, kTagPayload, &sec, &secBytes));
    XN_REQUIRE_TRUE(sec != nullptr);
    XN_CHECK_EQ(secBytes, 24);
    XN_CHECK_EQ(memcmp(sec, pay, 24), 0);
    XN_CHECK_STATUS(XnFormat_Section(&view, kTagArchMeta, &sec, &secBytes));
    XN_CHECK_EQ(secBytes, 16);
    XN_CHECK_EQ(memcmp(sec, meta, 16), 0);
    /* 标签不存在 ⇒ 报参数非法（不是"空段"）。 */
    XN_CHECK_STATUS_EQ(XnFormat_Section(&view, 0x12345678u, &sec, &secBytes), XN_BAD_PARAM);

    /* ── ⑥ 确定性：两次组装 ⇒ 逐字节相同 ───────────────────────────────── */
    XnBytes container2;
    memset(&container2, 0, sizeof(container2));
    container2.structSize = static_cast<int32_t>(sizeof(XnBytes));
    XN_CHECK_STATUS(XnFormat_Build(segs, 2, nullptr, arena, &container2));
    XN_CHECK_EQ(container2.bytes, container.bytes);
    XN_CHECK_EQ(memcmp(container.data, container2.data,
                        static_cast<size_t>(container.bytes)), 0);

    /* ── ⑦ CRC-32 的标准校验值（IEEE 802.3 对 "123456789" 的定值）──────── */
    XN_CHECK_EQ(XnFormat_Crc32(reinterpret_cast<const uint8_t*>("123456789"), 9),
                0xCBF43926u);
    XN_CHECK_EQ(XnFormat_Crc32(nullptr, 0), 0u);

    XnArena_Destroy(arena);
}

// ── L12-② 标量编解码：逐字段小端 + 对齐 + 失败不写缓冲 ───────────────────
XN_TEST(Unit, IoFormatScalars)
{
    /* ── 线型宽度是 ABI（2/4/8/4/8/8；哨兵为 0）────────────────────────── */
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_U16), 2);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_U32), 4);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_U64), 8);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_I32), 4);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_I64), 8);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_F64), 8);
    XN_CHECK_EQ(XnFormat_ScalarBytes(XN_FMT_NONE), 0);

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    XnFormatWriter* w = nullptr;
    XN_CHECK_STATUS(XnFormat_Writer_Create(arena, &w));
    XN_REQUIRE_TRUE(w != nullptr);

    /* ── 逐字段写入：u16 / u32 / u64 / i32 / i64 / f64 ─────────────────── */
    const uint16_t u16 = 0x0102u;
    const uint32_t u32 = 0x03040506u;
    const uint64_t u64 = 0x0706050403020100ull;
    const int32_t i32 = -2;
    const int64_t i64 = -3;
    const double f64 = 3.25;
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_U16, &u16, 1));
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_U32, &u32, 1));
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_U64, &u64, 1));
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_I32, &i32, 1));
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_I64, &i64, 1));
    XN_CHECK_STATUS(XnFormat_Writer_Put(w, XN_FMT_F64, &f64, 1));

    int64_t wBytes = 0;
    const uint8_t* wData = XnFormat_Writer_Data(w, &wBytes);
    XN_REQUIRE_TRUE(wData != nullptr);
    XN_CHECK_EQ(wBytes, 34);

    /* ── ① 小端字节序（**按字节核对**，不只看"解回来相等"）──────────────── */
    XN_CHECK_EQ(wData[0], static_cast<uint8_t>(0x02u));
    XN_CHECK_EQ(wData[1], static_cast<uint8_t>(0x01u));
    XN_CHECK_EQ(wData[2], static_cast<uint8_t>(0x06u));
    XN_CHECK_EQ(wData[3], static_cast<uint8_t>(0x05u));
    XN_CHECK_EQ(wData[4], static_cast<uint8_t>(0x04u));
    XN_CHECK_EQ(wData[5], static_cast<uint8_t>(0x03u));

    /* ── ② 实数恒为 IEEE-754 binary64（3.25 = 0x400A000000000000）──────── */
    const uint8_t* f64Bytes = wData + 26;
    XN_CHECK_EQ(f64Bytes[0], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[1], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[2], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[3], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[4], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[5], static_cast<uint8_t>(0x00u));
    XN_CHECK_EQ(f64Bytes[6], static_cast<uint8_t>(0x0Au));
    XN_CHECK_EQ(f64Bytes[7], static_cast<uint8_t>(0x40u));

    /* ── ③ 对齐：补齐写入 0 字节（段载荷区恒 8 字节对齐）───────────────── */
    XN_CHECK_STATUS(XnFormat_Writer_Align(w, 8));
    int64_t wBytes2 = 0;
    const uint8_t* wData2 = XnFormat_Writer_Data(w, &wBytes2);
    XN_REQUIRE_TRUE(wData2 != nullptr);
    XN_CHECK_EQ(wBytes2 % 8, 0);
    for (int64_t i = 34; i < wBytes2; ++i) {
        XN_CHECK_EQ(wData2[i], static_cast<uint8_t>(0));
    }

    /* ── ④ 读回：逐字段相等（往返正确）────────────────────────────────── */
    XnFormatReader r;
    memset(&r, 0, sizeof(r));
    XN_CHECK_STATUS(XnFormat_Reader_Init(&r, wData, wBytes));
    uint16_t ru16 = 0;
    uint32_t ru32 = 0;
    uint64_t ru64 = 0;
    int32_t ri32 = 0;
    int64_t ri64 = 0;
    double rf64 = 0.0;
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_U16, &ru16, 1));
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_U32, &ru32, 1));
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_U64, &ru64, 1));
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_I32, &ri32, 1));
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_I64, &ri64, 1));
    XN_CHECK_STATUS(XnFormat_Reader_Get(&r, XN_FMT_F64, &rf64, 1));
    XN_CHECK_EQ(ru16, u16);
    XN_CHECK_EQ(ru32, u32);
    XN_CHECK_EQ(ru64, u64);
    XN_CHECK_EQ(ri32, i32);
    XN_CHECK_EQ(ri64, i64);
    XN_CHECK_NEAR(rf64, f64, 0.0, "实数往返逐位相同");

    /* ── ⑤ 读越界 ⇒ 报畸形，且**不写目的数组**（半写出的数组更危险）───── */
    int32_t dst[4];
    memset(dst, 0x7F, sizeof(dst));
    XnFormatReader shortReader;
    memset(&shortReader, 0, sizeof(shortReader));
    XN_CHECK_STATUS(XnFormat_Reader_Init(&shortReader, wData, 3));
    XN_CHECK_STATUS_EQ(XnFormat_Reader_Get(&shortReader, XN_FMT_U32, dst, 1),
                       XN_IO_MALFORMED);
    XN_CHECK_EQ(dst[0], 0x7F7F7F7F);

    /* ── ⑥ 参数校验：哨兵线型 / 负元素数 / 空指针 ─────────────────────── */
    XN_CHECK_STATUS_EQ(XnFormat_Writer_Put(w, XN_FMT_NONE, &u16, 1), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Writer_Put(w, XN_FMT_U16, &u16, -1), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Writer_Put(nullptr, XN_FMT_U16, &u16, 1), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Reader_Get(&r, XN_FMT_NONE, &ru16, 1), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Reader_Get(&r, XN_FMT_U16, &ru16, -1), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Reader_Init(nullptr, wData, wBytes), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnFormat_Reader_Init(&r, wData, -1), XN_BAD_PARAM);
    XN_CHECK_EQ(XnFormat_Writer_Bytes(nullptr), 0);
    XN_CHECK_TRUE(XnFormat_Writer_Data(nullptr, nullptr) == nullptr);

    XnArena_Destroy(arena);
}

// ── L12-③ 损坏分级：魔数 / 头 CRC / 段 CRC / 截断 / 版本 / 上限 ───────────
XN_TEST(Unit, IoFormatFailurePaths)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    uint8_t meta[16];
    uint8_t pay[24];
    MakePayload(meta, 16);
    MakePayload(pay, 24);

    XnFormatSegment segs[2];
    memset(segs, 0, sizeof(segs));
    segs[0].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
    segs[0].tag = kTagArchMeta;
    segs[0].data = meta;
    segs[0].bytes = 16;
    segs[1].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
    segs[1].tag = kTagPayload;
    segs[1].data = pay;
    segs[1].bytes = 24;

    XnBytes container;
    memset(&container, 0, sizeof(container));
    container.structSize = static_cast<int32_t>(sizeof(XnBytes));
    XN_CHECK_STATUS(XnFormat_Build(segs, 2, nullptr, arena, &container));
    XN_REQUIRE_TRUE(container.data != nullptr);

    /* 容器字节在 Arena 里；改动它需要可写副本 ⇒ 复制到本地缓冲再改。 */
    const int32_t kBufMax = 512;
    uint8_t buf[kBufMax];
    XN_REQUIRE_TRUE(container.bytes <= kBufMax);
    memcpy(buf, container.data, static_cast<size_t>(container.bytes));

    /* ── ① 魔数被改 ⇒ XN_IO_FAULT（不是"版本不对"，也不是 CRC 错）────── */
    {
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(container.bytes));
        bad[0] = static_cast<uint8_t>(bad[0] ^ 0xFFu);
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(bad, container.bytes, nullptr, arena, &view),
                           XN_IO_FAULT);
    }

    /* ── ② 头部被改（头 CRC 覆盖 [0,28)）⇒ XN_IO_CRC ──────────────────── */
    {
        uint8_t bad[kBufMax];
        /* ⚠️ `container.bytes` 在本用例的前置步骤里**被故意改成负数**（头部损坏），
           而编译器**无法证明**此处它为正 ⇒ 直接 `static_cast<size_t>(负值)` 得到
           天文数字 ⇒ `memcpy` 的长度越界（`-Wstringop-overflow` 判红，且本质是 UB）。
           ⇒ 显式**收窄到非负**：为正时长度**逐字节不变**（判据不动），
           为非正时拷 0 字节（**不静默改判被测行为**）。 */
        const size_t copyLen = (container.bytes > 0) ? static_cast<size_t>(container.bytes) : 0U;
        memcpy(bad, buf, copyLen);
        bad[10] = static_cast<uint8_t>(bad[10] ^ 0x5Au);
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(bad, container.bytes, nullptr, arena, &view),
                           XN_IO_CRC);
    }

    /* ── ③ 段载荷被改 ⇒ XN_IO_CRC 且**坏段下标可定位** ─────────────────── */
    {
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(container.bytes));
        const uint64_t off1 = static_cast<uint64_t>(buf[64 + 8]) |
                              (static_cast<uint64_t>(buf[64 + 9]) << 8) |
                              (static_cast<uint64_t>(buf[64 + 10]) << 16) |
                              (static_cast<uint64_t>(buf[64 + 11]) << 24) |
                              (static_cast<uint64_t>(buf[64 + 12]) << 32) |
                              (static_cast<uint64_t>(buf[64 + 13]) << 40) |
                              (static_cast<uint64_t>(buf[64 + 14]) << 48) |
                              (static_cast<uint64_t>(buf[64 + 15]) << 56);
        bad[off1 + 3] = static_cast<uint8_t>(bad[off1 + 3] ^ 0x11u);
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(bad, container.bytes, nullptr, arena, &view),
                           XN_IO_CRC);
        XN_CHECK_EQ(view.badSection, 1);
    }

    /* ── ④ 截断 1 字节 ⇒ XN_IO_FAULT ──────────────────────────────────── */
    {
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, container.bytes - 1, nullptr, arena, &view),
                           XN_IO_FAULT);
    }

    /* ── ⑤ 主版本不同 ⇒ XN_IO_VERSION（**先把头 CRC 重算好**，否则先撞 CRC）─ */
    {
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(container.bytes));
        PutLe16(bad + 4, 99u);
        PutLe32(bad + 28, XnFormat_Crc32(bad, 28));
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(bad, container.bytes, nullptr, arena, &view),
                           XN_IO_VERSION);
    }

    /* ── ⑥ 安全上限：**分配前**中止（Arena 用量不得增加）────────────────── */
    {
        XnFormatLimits lim;
        memset(&lim, 0, sizeof(lim));
        lim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        lim.maxSections = 1;                          // 容器有 2 段 ⇒ 超限
        const int64_t before = XnArena_Bytes(arena);
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, container.bytes, &lim, arena, &view),
                           XN_IO_LIMIT);
        XN_CHECK_EQ(XnArena_Bytes(arena), before);
    }
    {
        /* 整文件字节上限：声明超限 ⇒ 拒读，且不分配。 */
        XnFormatLimits lim;
        memset(&lim, 0, sizeof(lim));
        lim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        lim.maxBytes = 16;                           // 容器远大于 16 字节
        const int64_t before = XnArena_Bytes(arena);
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, container.bytes, &lim, arena, &view),
                           XN_IO_LIMIT);
        XN_CHECK_EQ(XnArena_Bytes(arena), before);
    }

    /* ── ⑦ 组装侧：段数超上限 ⇒ 拒建（不产出半成品容器）───────────────── */
    {
        XnFormatLimits lim;
        memset(&lim, 0, sizeof(lim));
        lim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        lim.maxSections = 1;
        XnBytes out;
        memset(&out, 0, sizeof(out));
        out.structSize = static_cast<int32_t>(sizeof(XnBytes));
        out.bytes = 777;                             // 哨兵
        XN_CHECK_STATUS_EQ(XnFormat_Build(segs, 2, &lim, arena, &out), XN_IO_LIMIT);
        XN_CHECK_EQ(out.bytes, 777);
    }

    /* ── ⑧ 参数校验 ───────────────────────────────────────────────────── */
    {
        XnFormatView view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
        /* 空数据缓冲 + 声明长度 > 0 ⇒ 参数非法（长度与指针不自洽）。 */
        XN_CHECK_STATUS_EQ(XnFormat_Parse(nullptr, 1, nullptr, arena, &view), XN_BAD_PARAM);
        /* 空数据缓冲 + 长度 0 ⇒ 长度不足一个文件头 ⇒ 容器结构非法（非参数非法）。 */
        XN_CHECK_STATUS_EQ(XnFormat_Parse(nullptr, 0, nullptr, arena, &view), XN_IO_FAULT);
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, -1, nullptr, arena, &view), XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, container.bytes, nullptr, nullptr, &view),
                           XN_BAD_PARAM);
        view.structSize = static_cast<int32_t>(sizeof(XnFormatView)) + 1;
        XN_CHECK_STATUS_EQ(XnFormat_Parse(buf, container.bytes, nullptr, arena, &view),
                           XN_BAD_PARAM);
    }
    {
        XnBytes out;
        memset(&out, 0, sizeof(out));
        out.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS_EQ(XnFormat_Build(nullptr, 2, nullptr, arena, &out), XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnFormat_Build(segs, 0, nullptr, arena, &out), XN_BAD_PARAM);
    }

    /* ── ⑨ CL 侧"引擎默认"限额契约（`CL.h:177-178`）──────────────────────
     *   契约：`maxBytes <= 0` ⇒ 引擎默认 1 GiB；`maxMoves <= 0` ⇒ 引擎默认 1e8。
     *   归一化只在公共入口做一次，且**不得就地改写调用方的 `XnClOpts`**。
     *   本节把契约钉成**可观察**的行为：传 0 走默认路径（成功），传 0 与传
     *   "引擎默认的显式数值"产出的字节**逐字节相同**，而宿主显式给的**正数**
     *   上限照旧生效（不被放宽）。 */
    {
        /* ⑨-a 造一条 2 条 Move 的合法刀路（FEED 类；无圆弧字段）。 */
        XnToolpath* clTp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &clTp));
        XN_REQUIRE_TRUE(clTp != nullptr);
        for (int32_t i = 0; i < 2; ++i) {
            XnMove mv;
            memset(&mv, 0, sizeof(mv));
            mv.structSize = static_cast<int32_t>(sizeof(XnMove));
            mv.kind = XN_MOVE_FEED;
            mv.tool = 1;
            mv.pt = XnVec3{1.0 * static_cast<double>(i), 2.0, 3.0};
            mv.axis = XnAxis{0.0, 0.0, 1.0};
            mv.feed = 100.0;
            mv.speedMode = XN_SPEED_RPM;
            mv.rpm = 3000.0;
            mv.comp = XN_COMP_OFF;
            mv.link = XN_LINK_NONE;
            XN_CHECK_STATUS(XnToolpath_Push(clTp, &mv));
        }
        XN_CHECK_EQ(XnToolpath_Count(clTp), 2);

        XnClOpts clOpts;
        memset(&clOpts, 0, sizeof(clOpts));
        clOpts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
        clOpts.form = XN_CL_FORM_TEXT;
        clOpts.crlf = 0;
        clOpts.maxBytes = 0;   // "<= 0" = 引擎默认 1 GiB
        clOpts.maxMoves = 0;   // "<= 0" = 引擎默认 1e8

        /* ⑨-b 文本导出：传 0 ⇒ 走默认路径（**不再立刻** XN_IO_LIMIT）。 */
        XnClResult clRes;
        memset(&clRes, 0, sizeof(clRes));
        clRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(clTp, &clOpts, arena, &clRes));
        XN_CHECK_EQ(clRes.nMoves, 2);
        XN_REQUIRE_TRUE(clRes.text != nullptr);
        XN_REQUIRE_TRUE(clRes.bytes > 0);

        /* ⑨-c 归一化**不得**就地改写调用方的 `XnClOpts`（入参不可改写）。 */
        XN_CHECK_EQ(clOpts.maxBytes, 0);
        XN_CHECK_EQ(clOpts.maxMoves, 0);

        /* ⑨-d 文本导入：同样传 0 ⇒ 走默认路径。 */
        XnClResult clImp;
        memset(&clImp, 0, sizeof(clImp));
        clImp.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Import(reinterpret_cast<const uint8_t*>(clRes.text), clRes.bytes,
                                     &clOpts, arena, &clImp));
        XN_CHECK_EQ(clImp.nMoves, 2);
        XN_REQUIRE_TRUE(clImp.toolpath != nullptr);
        XN_CHECK_EQ(XnToolpath_Count(clImp.toolpath), 2);

        /* ⑨-e 二进制形态：导出/导入同样走默认路径。 */
        XnClOpts binOpts = clOpts;
        binOpts.form = XN_CL_FORM_BINARY;
        XnClResult binRes;
        memset(&binRes, 0, sizeof(binRes));
        binRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(clTp, &binOpts, arena, &binRes));
        XN_CHECK_EQ(binRes.nMoves, 2);
        XN_REQUIRE_TRUE(binRes.data != nullptr);
        XnClResult binImp;
        memset(&binImp, 0, sizeof(binImp));
        binImp.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Import(binRes.data, binRes.bytes, &binOpts, arena, &binImp));
        XN_CHECK_EQ(binImp.nMoves, 2);

        /* ⑨-f 负数同样是"用引擎默认"（契约写的是 `<= 0`，不是 `== 0`）。 */
        XnClOpts negOpts = clOpts;
        negOpts.maxBytes = -1;
        negOpts.maxMoves = -7;
        XnClResult negRes;
        memset(&negRes, 0, sizeof(negRes));
        negRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(clTp, &negOpts, arena, &negRes));
        XN_CHECK_EQ(negRes.nMoves, 2);
        XN_CHECK_EQ(negOpts.maxBytes, -1);
        XN_CHECK_EQ(negOpts.maxMoves, -7);

        /* ⑨-g 传"引擎默认的**显式数值**"⇒ 与传 0 的产出**逐字节相同**
         *   （默认路径与显式默认等价 ⇒ 归一化没有偷偷换掉别的语义）。 */
        XnClOpts defOpts = clOpts;
        defOpts.maxBytes = 1073741824LL;   // 1 GiB（二进制 GiB = 1024^3）
        defOpts.maxMoves = 100000000;      // 1e8
        XnClResult defRes;
        memset(&defRes, 0, sizeof(defRes));
        defRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(clTp, &defOpts, arena, &defRes));
        XN_CHECK_EQ(defRes.bytes, clRes.bytes);
        XN_REQUIRE_TRUE(defRes.text != nullptr);
        XN_CHECK_TRUE(memcmp(defRes.text, clRes.text, static_cast<size_t>(clRes.bytes)) == 0);

        /* ⑨-h 宿主显式给的**正数**上限照旧生效（不被放宽到引擎默认）。 */
        XnClOpts tightMoves = clOpts;
        tightMoves.maxMoves = 1;   // 刀路有 2 条 ⇒ 超限
        XnClResult tightMovesRes;
        memset(&tightMovesRes, 0, sizeof(tightMovesRes));
        tightMovesRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS_EQ(XnCl_Export(clTp, &tightMoves, arena, &tightMovesRes), XN_IO_LIMIT);

        XnClOpts tightBytes = clOpts;
        tightBytes.maxBytes = 1;   // 文本远大于 1 字节 ⇒ 超限
        XnClResult tightBytesRes;
        memset(&tightBytesRes, 0, sizeof(tightBytesRes));
        tightBytesRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS_EQ(XnCl_Export(clTp, &tightBytes, arena, &tightBytesRes), XN_IO_LIMIT);

        XnClOpts tightBin = binOpts;
        tightBin.maxMoves = 1;
        XnClResult tightBinRes;
        memset(&tightBinRes, 0, sizeof(tightBinRes));
        tightBinRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS_EQ(XnCl_Export(clTp, &tightBin, arena, &tightBinRes), XN_IO_LIMIT);

        /* ⑨-j **W198（D-109 ③）：`form` 的值域外 ⇒ 守卫**自身**曾成缺陷**——
         *   `form` 是**公共结构体 `XnClOpts` 的字段** ⇒ 宿主**可构造** ⇒ 属
         *   **引擎外**的值 ⇒ 越界值**一读即 UB** ⇒ "先读再判"的守卫**自身**成了
         *   缺陷。**注入手法**：**按字节偏移 `memcpy`** 写原始整数——**不得**写
         *   `opts.form = 99`（**把越界整数转成枚举本身就是第二处 UB**，那样注入点
         *   自己先炸 ⇒ 证明不了引擎读点）。**判据与错误码一字未动**（D-102 ①）：
         *   仍只放行 `TEXT` / `BINARY`、仍报 `XN_BAD_PARAM`。 */
        {
            XnClOpts badForm = clOpts;
            const int32_t kBadRaw = 99;   // 值域外的整数
            memcpy(reinterpret_cast<unsigned char*>(&badForm) + offsetof(XnClOpts, form),
                   &kBadRaw, sizeof(kBadRaw));
            XnClResult badFormRes;
            memset(&badFormRes, 0, sizeof(badFormRes));
            badFormRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
            XN_CHECK_STATUS_EQ(XnCl_Export(clTp, &badForm, arena, &badFormRes), XN_BAD_PARAM);
            /* 失败路径**不改写调用方出参**（两段式失败契约）⇒ 计数仍为 0。 */
            XN_CHECK_EQ(badFormRes.nMoves, 0);
            XN_CHECK_TRUE(badFormRes.text == nullptr);
        }

        /* ⑨-i 等价性比对同样走默认路径（传 0 不再立刻 XN_IO_LIMIT）。 */
        XnClBlob blobA;
        memset(&blobA, 0, sizeof(blobA));
        blobA.structSize = static_cast<int32_t>(sizeof(XnClBlob));
        blobA.data = reinterpret_cast<const uint8_t*>(clRes.text);
        blobA.bytes = clRes.bytes;
        XnClBlob blobB = blobA;
        XnClDiff clDiff;
        memset(&clDiff, 0, sizeof(clDiff));
        clDiff.structSize = static_cast<int32_t>(sizeof(XnClDiff));
        XN_CHECK_STATUS(XnCl_Equivalent(&blobA, &blobB, &clOpts, &clDiff));
        XN_CHECK_EQ(clDiff.equal, 1);

        XnClBlob binBlobA;
        memset(&binBlobA, 0, sizeof(binBlobA));
        binBlobA.structSize = static_cast<int32_t>(sizeof(XnClBlob));
        binBlobA.data = binRes.data;
        binBlobA.bytes = binRes.bytes;
        XnClBlob binBlobB = binBlobA;
        XnClDiff binDiff;
        memset(&binDiff, 0, sizeof(binDiff));
        binDiff.structSize = static_cast<int32_t>(sizeof(XnClDiff));
        XN_CHECK_STATUS(XnCl_Equivalent(&binBlobA, &binBlobB, &binOpts, &binDiff));
        XN_CHECK_EQ(binDiff.equal, 1);
    }

    /* ── ⑩ XNFormat 侧"引擎默认"与"夹取"契约（`XNFormat.h:183-191`）────────
     *   ① `<= 0` = 引擎默认：传 0 **不是**"上限为 0"，而是"用引擎默认"
     *      ⇒ 1 段容器在 `maxSections = 0` 下**必须建得出来**。
     *   ② 默认值本身：4097 段在 `maxSections = 0` 下**必须被拒**
     *      ⇒ 有效上限恰为 4096（既非 0，也非"无限"）。
     *   ③ 夹取："宿主可收紧，**不可放宽到超过引擎默认**" ⇒ 宿主要 5000 段
     *      （> 引擎默认 4096）时，4097 段**仍被拒**（不夹取就会被放行）。 */
    {
        /* ⑩-a 1 段 + `maxSections = 0` / `maxBytes = 0` ⇒ 走引擎默认。 */
        XnFormatSegment one[1];
        memset(one, 0, sizeof(one));
        one[0].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
        one[0].tag = kTagPayload;
        one[0].data = pay;
        one[0].bytes = 24;
        XnFormatLimits defLim;
        memset(&defLim, 0, sizeof(defLim));
        defLim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        defLim.maxSections = 0;   // "<= 0" = 引擎默认 4096
        defLim.maxBytes = 0;      // "<= 0" = 引擎默认 2 GiB
        XnBytes defOut;
        memset(&defOut, 0, sizeof(defOut));
        defOut.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS(XnFormat_Build(one, 1, &defLim, arena, &defOut));
        XN_CHECK_TRUE(defOut.bytes > 0);
    }
    {
        /* ⑩-b 4097 段：超引擎默认 4096 ⇒ 必被拒（默认路径与夹取路径各验一次）。 */
        static XnFormatSegment many[4097];
        static uint8_t oneByte[1];
        oneByte[0] = 0x5Au;
        for (int32_t i = 0; i < 4097; ++i) {
            memset(&many[i], 0, sizeof(many[i]));
            many[i].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
            many[i].tag = 0x1000u + static_cast<uint32_t>(i);
            many[i].data = oneByte;
            many[i].bytes = 1;
        }
        XnFormatLimits lim;
        memset(&lim, 0, sizeof(lim));
        lim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        lim.maxSections = 0;   // "<= 0" = 引擎默认 4096 ⇒ 4097 超限
        XnBytes out;
        memset(&out, 0, sizeof(out));
        out.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS_EQ(XnFormat_Build(many, 4097, &lim, arena, &out), XN_IO_LIMIT);

        /* 夹取：宿主要 5000 段（> 引擎默认 4096）⇒ 仍按 4096 判 ⇒ 同样被拒。 */
        lim.maxSections = 5000;
        memset(&out, 0, sizeof(out));
        out.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS_EQ(XnFormat_Build(many, 4097, &lim, arena, &out), XN_IO_LIMIT);
    }

    /* ── ⑪ 三处限额契约缺口（rev3；负责人裁定 D-115）───────────────────────
     *   契约真值源：`XNFormat.h:183-191`（六个上限字段"`<= 0` = 引擎默认" +
     *   "宿主可收紧、**不可放宽到超过引擎默认**"）与 `CL.h:177`（`maxBytes`
     *   覆盖"导出结果 / **输入数据**"）。
     *   ① 缺口①（`Archive.cpp` 的 `ResolveLimits` 只归一化三个字段）：宿主把
     *      `maxRecords` 收紧到 1 ⇒ 归档**读入**必须被拒（`XN_IO_LIMIT`）。
     *   ② 缺口②（`Project.cpp` 的字符串比较点吃**本地常量** `kMaxStringBytes`）：
     *      宿主把 `maxStringBytes` 收紧到 8 ⇒ 超长串必须被拒。
     *   ③ 缺口③（`CL.cpp` 的**文本导入**不施加 `maxBytes`）：宿主把 `maxBytes`
     *      收紧到 16 ⇒ 文本导入必须被拒。
     *   三条都断言**失败路径不改写调用方出参**（哨兵保持原值）与
     *   **入参不被就地改写**（归一化只产生局部副本）。 */
    {
        /* ⑪-a 归档：造一个 **200 标记成链**的归档（内容区按格式规范**逐字段手写**）。
         *   标记数取 200 是为了两件事：① 标记表分配 = 200×32 = 6400 字节 ⇒
         *   可用"Arena 增量 < 6400"证明**上限判定在标记表分配之前**；
         *   ② 祖先链长 200 > 引擎默认深度 64 ⇒ 可验 `maxDepth` 的施加点。 */
        const int32_t kMarkBytes = 32;
        const int32_t kMarkCount = 200;
        const int32_t kContentBytes = 4 + kMarkCount * kMarkBytes + 4;
        uint8_t content[kContentBytes];
        memset(content, 0, sizeof(content));
        PutLe32(content + 0, static_cast<uint32_t>(kMarkCount));      // nMarks = 200
        for (int32_t i = 0; i < kMarkCount; ++i) {
            uint8_t* e = content + 4 + i * kMarkBytes;
            PutLe64(e + 0, static_cast<uint64_t>(i + 1));              // markId
            PutLe64(e + 8, (i == 0) ? static_cast<uint64_t>(-1)
                                    : static_cast<uint64_t>(i));       // parentMarkId（成链）
            PutLe32(e + 16, static_cast<uint32_t>(XN_ARCHREC_MARK));
            PutLe32(e + 20, 0u);                                       // opCount
            PutLe64(e + 24, 0u);                                       // contentBytes
        }
        PutLe32(content + 4 + kMarkCount * kMarkBytes, 0u);           // nOps = 0

        XnArchiveMeta arcMeta;
        memset(&arcMeta, 0, sizeof(arcMeta));
        arcMeta.structSize = static_cast<int32_t>(sizeof(XnArchiveMeta));
        arcMeta.versionMajor = 1;
        arcMeta.versionMinor = 0;
        arcMeta.baseMarkId = 1;
        arcMeta.nMarks = kMarkCount;
        arcMeta.nOps = 0;
        arcMeta.createdUnixMs = 1700000000000ll;            // **固定时间戳**（不取宿主时钟）
        XnArchivePayload arcPayload;
        memset(&arcPayload, 0, sizeof(arcPayload));
        arcPayload.structSize = static_cast<int32_t>(sizeof(XnArchivePayload));
        arcPayload.data = content;
        arcPayload.bytes = kContentBytes;
        XnBytes arcBytes;
        memset(&arcBytes, 0, sizeof(arcBytes));
        arcBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS(XnArchive_Write(&arcMeta, &arcPayload, nullptr, arena, &arcBytes));
        XN_REQUIRE_TRUE(arcBytes.bytes > 0);

        /* ⑪-a-1 合法路径：默认上限 ⇒ 读得出来（200 个标记）。 */
        XnArchiveContent arcOk;
        memset(&arcOk, 0, sizeof(arcOk));
        arcOk.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
        XN_CHECK_STATUS(XnArchive_Read(arcBytes.data, arcBytes.bytes, nullptr, arena, &arcOk));
        XN_CHECK_EQ(arcOk.nMarks, kMarkCount);

        /* ⑪-a-2 缺口①：宿主收紧 `maxRecords = 1`（归档有 200 条记录）⇒ 必须被拒；
         *   且**标记表分配之前**中止（Arena 增量 < 200×32 = 6400 字节）、
         *   **不改写调用方出参**。 */
        XnFormatLimits arcLim;
        memset(&arcLim, 0, sizeof(arcLim));
        arcLim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        arcLim.maxRecords = 1;
        XnArchiveContent arcTight;
        memset(&arcTight, 0, sizeof(arcTight));
        arcTight.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
        arcTight.nMarks = 777;                              // 哨兵
        const int64_t arcBefore = XnArena_Bytes(arena);
        XN_CHECK_STATUS_EQ(XnArchive_Read(arcBytes.data, arcBytes.bytes, &arcLim, arena, &arcTight),
                           XN_IO_LIMIT);
        XN_CHECK_EQ(arcTight.nMarks, 777);                 // 失败不改写调用方出参
        XN_CHECK_TRUE(XnArena_Bytes(arena) - arcBefore < kMarkCount * kMarkBytes);
        XN_CHECK_EQ(arcLim.maxRecords, 1);                  // 入参未被就地改写

        /* ⑪-a-3 `maxDepth` 的施加点：祖先链 = 标记树深度（`XNFormat.h:190`）。
         *   深度 10（≤ 引擎默认 64）⇒ 回放成功；深度 100（> 64）⇒ 拒（限额）。 */
        {
            XnArchiveContent deep;
            memset(&deep, 0, sizeof(deep));
            deep.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
            deep.nMarks = 777;                              // 哨兵
            XN_CHECK_STATUS(XnArchive_ReplayToMark(arcBytes.data, arcBytes.bytes, 10, nullptr,
                                                   arena, &deep));
            XN_CHECK_EQ(deep.nMarks, 0);                    // 成功路径：产出纯快照（标记表为空）

            XnArchiveContent tooDeep;
            memset(&tooDeep, 0, sizeof(tooDeep));
            tooDeep.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
            tooDeep.nMarks = 777;                           // 哨兵
            XN_CHECK_STATUS_EQ(XnArchive_ReplayToMark(arcBytes.data, arcBytes.bytes, 100, nullptr,
                                                      arena, &tooDeep),
                               XN_IO_LIMIT);
            XN_CHECK_EQ(tooDeep.nMarks, 777);               // 失败不改写调用方出参
        }

        /* ⑪-b 工程文件：一条 13 字节的相对路径（宿主收紧到 8 ⇒ 超限）。 */
        XnProjectResource res;
        memset(&res, 0, sizeof(res));
        res.structSize = static_cast<int32_t>(sizeof(XnProjectResource));
        res.id = 1;
        res.relPath = "part-0001.stp";                      // 13 字节 > 8
        res.uri = nullptr;
        res.bytes = 0;
        res.crc = 0;
        XnProject proj;
        memset(&proj, 0, sizeof(proj));
        proj.structSize = static_cast<int32_t>(sizeof(XnProject));
        proj.meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
        proj.meta.versionMajor = 1;
        proj.meta.versionMinor = 0;
        proj.meta.unit = XN_UNIT_MM;
        proj.meta.feedUnit = XN_UNIT_MM_MIN;
        proj.meta.strategyVersion = 1;
        proj.nResources = 1;
        proj.resources = &res;
        XnBytes projBytes;
        memset(&projBytes, 0, sizeof(projBytes));
        projBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS(XnProject_Write(&proj, nullptr, arena, &projBytes));
        XN_REQUIRE_TRUE(projBytes.bytes > 0);

        /* ⑪-b-1 合法路径：默认上限 ⇒ 读得出来，串原样。 */
        XnProjectLoad loadOk;
        memset(&loadOk, 0, sizeof(loadOk));
        loadOk.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
        XN_CHECK_STATUS(XnProject_Read(projBytes.data, projBytes.bytes, nullptr, arena, &loadOk));
        XN_CHECK_EQ(loadOk.project.nResources, 1);
        XN_REQUIRE_TRUE(loadOk.project.resources != nullptr);
        XN_CHECK_TRUE(strcmp(loadOk.project.resources[0].relPath, "part-0001.stp") == 0);

        /* ⑪-b-2 裁决②（W74）：宿主收紧 `maxStringBytes = 8` ⇒ 超长串必须被拒，
         *   错误码是 **`XN_IO_LIMIT`**（**不是** `XN_IO_MALFORMED`）：**超限不是
         *   文件损坏**——宿主收紧了自己配的上限却被告知"文件损坏"会**误诊**。
         *   记录层读函数是**内部**函数（`static`）⇒ 内部可区分"超限"与"格式
         *   错"（读取游标的**内部**失败细分），公共入口把"超限"映射成
         *   `XN_IO_LIMIT`，**其余解析失败仍逐字保持 `XN_IO_MALFORMED`**。
         *   ⚠️ **判别性**：pristine 树此处返回 `XN_IO_MALFORMED` ⇒ 本断言**红**。 */
        XnFormatLimits projLim;
        memset(&projLim, 0, sizeof(projLim));
        projLim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        projLim.maxStringBytes = 8;
        XnProjectLoad loadTight;
        memset(&loadTight, 0, sizeof(loadTight));
        loadTight.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
        loadTight.project.nResources = 777;                // 哨兵
        XN_CHECK_STATUS_EQ(XnProject_Read(projBytes.data, projBytes.bytes, &projLim, arena,
                                           &loadTight),
                           XN_IO_LIMIT);
        XN_CHECK_EQ(loadTight.project.nResources, 777);    // 失败不改写调用方出参
        XN_CHECK_EQ(projLim.maxStringBytes, 8);            // 入参未被就地改写
        XN_CHECK_EQ(loadTight.diag.fault, XN_IOFAULT_LIMIT);  // 诊断分类：超限，不是损坏

        /* ⑪-b-3 裁决①（W74）：**写端也施加** `maxStringBytes` ⇒ 往返不变式。
         *   宿主收紧到 8 ⇒ 13 字节的串**写不进去** ⇒ 引擎**不会**写出一个
         *   "自己读不回来"的工程文件（pristine 树写端**不判上限** ⇒ 此处返回
         *   `XN_OK` ⇒ 写出了读不回来的文件 ⇒ 本断言**红**）。
         *   ⚠️ 写端此前**无判据** ⇒ 无既有错误码可沿用 ⇒ 报 `XN_IO_LIMIT`
         *   （与裁决②同口径：超限不是格式错；且已是 `XnProject_Write` 头注里
         *   登记的 `@retval`）。 */
        XnBytes projTightBytes;
        memset(&projTightBytes, 0, sizeof(projTightBytes));
        projTightBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
        projTightBytes.bytes = 777;                       // 哨兵：失败不改写调用方出参
        XN_CHECK_STATUS_EQ(XnProject_Write(&proj, &projLim, arena, &projTightBytes),
                           XN_IO_LIMIT);
        XN_CHECK_EQ(projTightBytes.bytes, 777);           // 失败不改写调用方出参
        XN_CHECK_EQ(projLim.maxStringBytes, 8);           // 入参未被就地改写

        /* ⑪-b-4 往返不变式的**正面一半**：**收紧后放行的串，读得回来**。
         *   5 字节的相对路径（<= 8）⇒ 写端放行 ⇒ 读端**一定**放行（逐字节相同）。
         *   ⇒ "引擎写出的文件，引擎必然读得回来"（写端与读端用**同一份**归一化
         *   后的 `lim.maxStringBytes`）。 */
        XnProjectResource smallRes;
        memset(&smallRes, 0, sizeof(smallRes));
        smallRes.structSize = static_cast<int32_t>(sizeof(XnProjectResource));
        smallRes.id = 1;
        smallRes.relPath = "p.stp";                       // 5 字节 <= 8
        smallRes.uri = nullptr;                           // 0 字节
        smallRes.bytes = 0;
        smallRes.crc = 0;
        XnProject smallProj;
        memset(&smallProj, 0, sizeof(smallProj));
        smallProj.structSize = static_cast<int32_t>(sizeof(XnProject));
        smallProj.meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
        smallProj.meta.versionMajor = 1;
        smallProj.meta.versionMinor = 0;
        smallProj.meta.unit = XN_UNIT_MM;
        smallProj.meta.feedUnit = XN_UNIT_MM_MIN;
        smallProj.meta.strategyVersion = 1;
        smallProj.nResources = 1;
        smallProj.resources = &smallRes;
        XnBytes smallBytes;
        memset(&smallBytes, 0, sizeof(smallBytes));
        smallBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS(XnProject_Write(&smallProj, &projLim, arena, &smallBytes));
        XN_REQUIRE_TRUE(smallBytes.bytes > 0);
        XnProjectLoad smallLoad;
        memset(&smallLoad, 0, sizeof(smallLoad));
        smallLoad.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
        XN_CHECK_STATUS(XnProject_Read(smallBytes.data, smallBytes.bytes, &projLim, arena,
                                       &smallLoad));
        XN_CHECK_EQ(smallLoad.project.nResources, 1);
        XN_REQUIRE_TRUE(smallLoad.project.resources != nullptr);
        XN_CHECK_TRUE(strcmp(smallLoad.project.resources[0].relPath, "p.stp") == 0);

        /* ⑪-b-5 **合法路径逐位不变**：默认上限与宽松上限写出的字节
         *   **完全相同** ⇒ 写端的限额接线**没有扰动合法写入**。 */
        {
            XnBytes defBytes;
            memset(&defBytes, 0, sizeof(defBytes));
            defBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
            XN_CHECK_STATUS(XnProject_Write(&smallProj, nullptr, arena, &defBytes));
            XN_REQUIRE_TRUE(defBytes.bytes > 0);
            XnFormatLimits looseLim;
            memset(&looseLim, 0, sizeof(looseLim));
            looseLim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
            looseLim.maxStringBytes = 4096;               // 宽松（串只有 5 字节）
            XnBytes looseBytes;
            memset(&looseBytes, 0, sizeof(looseBytes));
            looseBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
            XN_CHECK_STATUS(XnProject_Write(&smallProj, &looseLim, arena, &looseBytes));
            XN_REQUIRE_TRUE(looseBytes.bytes > 0);
            XN_CHECK_EQ(defBytes.bytes, looseBytes.bytes);
            XN_REQUIRE_TRUE(defBytes.data != nullptr && looseBytes.data != nullptr);
            XN_CHECK_TRUE(memcmp(defBytes.data, looseBytes.data,
                                 static_cast<size_t>(defBytes.bytes)) == 0);
            XN_NOTE("工程文件写出口径：bytes=%lld crc=%u（合法路径逐位不变的指纹）",
                    static_cast<long long>(defBytes.bytes),
                    XnFormat_Crc32(defBytes.data, defBytes.bytes));
        }

        /* ⑪-b-6 **默认路径的行为变化**（裁决①要的效果，**不是意外**）：默认
         *   `maxStringBytes = 4096` ⇒ 超过 4096 字节的串**写不进**（pristine 树
         *   写端**不判上限** ⇒ 此处写成功 ⇒ 断言**红**）。 */
        {
            static char longPath[4098];
            memset(longPath, 'a', 4097);
            longPath[4097] = '\0';                   // 4097 字节 > 默认 4096
            XnProjectResource longRes = res;         // 复用其余合法字段
            longRes.relPath = longPath;
            XnProject longProj = proj;
            longProj.resources = &longRes;
            XnBytes longBytes;
            memset(&longBytes, 0, sizeof(longBytes));
            longBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
            longBytes.bytes = 777;                   // 哨兵
            XN_CHECK_STATUS_EQ(XnProject_Write(&longProj, nullptr, arena, &longBytes),
                               XN_IO_LIMIT);
            XN_CHECK_EQ(longBytes.bytes, 777);       // 失败不改写调用方出参
        }

        /* ⑪-b-7 **校验入口的串超长定位**（W77；D-122 ② 的"能做的部分"）：
         *   `XnProject_Validate` **读**字符串 ⇒ 在那里施加**同一份**归一化上限
         *   ⇒ 报得出**是哪一条**：**表 + 字段**在诊断消息里、**记录下标**在
         *   `diag.index`、**记录 id** 在 `diag.objectId`。
         *   ⚠️ **判别性**：pristine 树**不校验字符串长度** ⇒ 此处返回 `XN_OK`
         *   ⇒ 本断言**红**。 */
        {
            static char vLongPath[4098];
            memset(vLongPath, 'c', 4097);
            vLongPath[4097] = '\0';                 // 4097 字节 > 默认 4096
            XnProjectResource vRes = res;           // 复用其余合法字段
            vRes.relPath = vLongPath;
            XnProject vProj = proj;
            vProj.resources = &vRes;
            XnProjectDiag vDiag;
            memset(&vDiag, 0, sizeof(vDiag));
            vDiag.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
            XN_CHECK_STATUS_EQ(XnProject_Validate(&vProj, nullptr, &vDiag), XN_IO_LIMIT);
            XN_CHECK_EQ(vDiag.fault, XN_IOFAULT_LIMIT);   // 超限，不是损坏
            XN_CHECK_EQ(vDiag.objectId, 1);               // 资源 id
            XN_CHECK_EQ(vDiag.index, 0);                  // 表内第 0 条资源
            XN_REQUIRE_TRUE(vDiag.message != nullptr);
            XN_CHECK_TRUE(strstr(vDiag.message, "资源表") != nullptr);
            XN_CHECK_TRUE(strstr(vDiag.message, "相对路径") != nullptr);
        }

        /* ⑪-b-8 **宿主的收紧同样生效**（上限取**归一化后**的那一份）：收紧到 8
         *   ⇒ 13 字节的相对路径超限 ⇒ 定位到**同一条**（资源表 / 第 0 条 /
         *   id=1）⇒ 判据不吃**本地常量**（那会让宿主的收紧被静默忽略）。 */
        {
            XnProjectDiag tDiag;
            memset(&tDiag, 0, sizeof(tDiag));
            tDiag.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
            XN_CHECK_STATUS_EQ(XnProject_Validate(&proj, &projLim, &tDiag), XN_IO_LIMIT);
            XN_CHECK_EQ(tDiag.fault, XN_IOFAULT_LIMIT);
            XN_CHECK_EQ(tDiag.objectId, 1);
            XN_CHECK_EQ(tDiag.index, 0);
            XN_REQUIRE_TRUE(tDiag.message != nullptr);
            XN_CHECK_TRUE(strstr(tDiag.message, "资源表") != nullptr);
        }

        /* ⑪-b-9 **W97：三个容差的非有限拒绝**（D-94 第三类浮点入参审计）——
         *   `meta.chordTol` / `meta.surfTol` / `meta.geomTol` 是**冻结头里的可写
         *   字段** ⇒ 调用方能在写盘前把它们改成 `NaN` / `±Inf`；而写端
         *   `WriteMeta` **原样写入** ⇒ 非有限容差会被**持久化**进"工艺资产的交付
         *   物"、读端再**原样读回** ⇒ 一颗"打开时才炸"的雷 ⇒ 校验入口与写入口
         *   **各自**拒。**只报错、绝不修正**（不夹值、不换缺省）⇒ 码
         *   `XN_BAD_PARAM`（D-102 ①：新增的非有限拒绝统一报该码；既有守卫的判据
         *   与错误码**一字未动**）；拒绝**发生在任何分配与落笔之前** ⇒ 出参**逐
         *   字节未改写**（哨兵）、Arena **未分配**。
         *   **反向判据**（防过度校验）：`0` 与负值是**合法**容差 ⇒ 不得被拒。 */
        {
            const double kNan = std::numeric_limits<double>::quiet_NaN();
            const double kInf = std::numeric_limits<double>::infinity();
            const double kBadTol[3] = { kNan, kInf, -kInf };

            /* ① 三个字段 × 三种非有限值 ⇒ 校验入口与写入口**各自**拒。 */
            for (int32_t field = 0; field < 3; ++field) {
                for (int32_t which = 0; which < 3; ++which) {
                    XnProject bad = proj;
                    double* target = (field == 0) ? &bad.meta.chordTol
                                   : ((field == 1) ? &bad.meta.surfTol
                                                   : &bad.meta.geomTol);
                    *target = kBadTol[which];

                    XnProjectDiag bDiag;
                    memset(&bDiag, 0, sizeof(bDiag));
                    bDiag.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
                    XN_CHECK_STATUS_EQ(XnProject_Validate(&bad, nullptr, &bDiag),
                                       XN_BAD_PARAM);
                    XN_REQUIRE_TRUE(bDiag.message != nullptr);
                    XN_CHECK_TRUE(strstr(bDiag.message, "meta.") != nullptr);

                    XnBytes bBytes;
                    memset(&bBytes, 0x5A, sizeof(bBytes));
                    bBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
                    bBytes.bytes = 777;                        // 哨兵
                    const XnBytes bBefore = bBytes;
                    const int64_t arenaBefore = XnArena_Bytes(arena);
                    XN_CHECK_STATUS_EQ(XnProject_Write(&bad, nullptr, arena, &bBytes),
                                       XN_BAD_PARAM);
                    XN_CHECK_TRUE(memcmp(&bBytes, &bBefore, sizeof(bBytes)) == 0);
                    XN_CHECK_EQ(XnArena_Bytes(arena), arenaBefore);
                }
            }

            /* ② 反向判据：`0` / 负值 / 正常值都是**合法**容差 ⇒ 不得被拒。 */
            {
                const double kLegalTol[3] = { 0.0, -0.01, 0.01 };
                for (int32_t i = 0; i < 3; ++i) {
                    XnProject ok = proj;
                    ok.meta.chordTol = kLegalTol[i];
                    ok.meta.surfTol = kLegalTol[i];
                    ok.meta.geomTol = kLegalTol[i];
                    XnProjectDiag oDiag;
                    memset(&oDiag, 0, sizeof(oDiag));
                    oDiag.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
                    XN_CHECK_STATUS_EQ(XnProject_Validate(&ok, nullptr, &oDiag), XN_OK);
                    XnBytes oBytes;
                    memset(&oBytes, 0, sizeof(oBytes));
                    oBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
                    XN_CHECK_STATUS(XnProject_Write(&ok, nullptr, arena, &oBytes));
                    XN_CHECK_TRUE(oBytes.bytes > 0);
                }
            }
            XN_NOTE("W97 实测：三个容差任一为 NaN/±Inf ⇒ 校验入口与写入口均报 "
                    "XN_BAD_PARAM，出参逐字节未改写、Arena 未分配；0 与负值仍合法");
        }

        /* ⑪-b-10 **0.2.0 第 10 项（前半）：读回路径的非有限拒绝**——机床 / 刀具 /
         *   工序三族的浮点承载此前**只搬运不判定**（写端 `BinF64` **原样写**、读端
         *   `RdF64` **原样读**）⇒ 外来工程文件里的非有限浮点会**原样进引擎**（零
         *   告警）。而建机期（`XnMachine_Create`）/ 建刀期（`XnTool_Create`）的守卫
         *   **不支配**读回路径 ⇒ 读端必须**自守**。
         *   ⇒ 非有限 ⇒ **`XN_BAD_PARAM`**（"调用方责任"：文件里存了非有限浮点）、
         *   **只报错不修正**（不夹值、不换缺省、不静默钳制）、**只判非有限**
         *   （`0` 与负值是合法语义）、**出参逐字节未改写**。
         *   ⚠️ **写端尚未对称**（待裁项 ⑪）：写端仍**原样写出**非有限值 ⇒ 本块
         *   **用写端造出坏文件**（这既是造坏文件的手段，也是该缺口的可复现证据）。 */
        {
            const double kNan = std::numeric_limits<double>::quiet_NaN();
            const double kInf = std::numeric_limits<double>::infinity();
            const double kBad[3] = { kNan, kInf, -kInf };

            /* 造一条**自洽**的工程：1 台机床 + 1 把刀 + 1 道工序（带 1 个参数）。 */
            XnProjectMachine mach;
            memset(&mach, 0, sizeof(mach));
            mach.structSize = static_cast<int32_t>(sizeof(XnProjectMachine));
            mach.id = 11;
            mach.settleTimeMs = 100;
            mach.name = "M1";
            mach.chain.nJoints = 3;
            mach.chain.kin = XN_KIN_3AXIS;
            mach.spindle.rpmMin = 1000;
            mach.spindle.rpmMax = 8000;
            mach.spindle.powerKw = 15.0;
            mach.spindle.torqueNm = 80.0;
            mach.feedOverride = 1.0;
            mach.rapidOverride = 1.0;

            XnProjectTool tool;
            memset(&tool, 0, sizeof(tool));
            tool.structSize = static_cast<int32_t>(sizeof(XnProjectTool));
            tool.id = 21;
            tool.number = 1;
            tool.gauge = 1;
            tool.kind = XN_TOOL_MILL;
            tool.geom = XN_GEOM_FLAT;
            tool.name = "T1";
            tool.dia = 10.0;
            tool.cornerR = 0.5;
            tool.fluteLen = 20.0;
            tool.fluteZ = 3.0;
            tool.shankDia = 6.0;
            tool.fluteToHolder = 25.0;
            tool.fluteRake = 0.0;
            tool.fluteHelix = 30.0;
            tool.wearR = 0.0;
            tool.maxVc = 120.0;
            tool.maxFz = 0.05;
            tool.maxAe = 2.0;
            tool.maxAp = 5.0;
            tool.balance = 0.0;

            XnProjectParam prm;
            memset(&prm, 0, sizeof(prm));
            prm.structSize = static_cast<int32_t>(sizeof(XnProjectParam));
            prm.type = XN_PROJPARAM_REAL;
            prm.key = "stepdown";
            prm.text = nullptr;
            prm.num = 1.5;
            prm.refId = -1;
            prm.vec[0] = 0.5;
            prm.vec[1] = 0.0;
            prm.vec[2] = 0.0;

            XnProjectOperation op;
            memset(&op, 0, sizeof(op));
            op.structSize = static_cast<int32_t>(sizeof(XnProjectOperation));
            op.id = 31;
            op.groupId = -1;                                // 无工序组（-1 = 无，合法）
            op.toolId = tool.id;                            // 引用闭合
            op.number = 1;
            op.seq = 1;
            op.enabled = 1;
            op.simulated = 0;
            op.stockAllow = 0.5;
            op.strategyVersion = 1;
            op.strategy = "profile";
            op.comment = nullptr;
            op.nParams = 1;
            op.params = &prm;

            XnProject base;
            memset(&base, 0, sizeof(base));
            base.structSize = static_cast<int32_t>(sizeof(XnProject));
            base.meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
            base.meta.versionMajor = 1;
            base.meta.versionMinor = 0;
            base.meta.unit = XN_UNIT_MM;
            base.meta.feedUnit = XN_UNIT_MM_MIN;
            base.meta.strategyVersion = 1;
            base.nMachines = 1;
            base.machines = &mach;
            base.nTools = 1;
            base.tools = &tool;
            base.nOperations = 1;
            base.operations = &op;

            /* ① **合法路径逐位不变**：默认上限 ⇒ 写得进、读得回，浮点**逐位相同**。 */
            {
                XnBytes good;
                memset(&good, 0, sizeof(good));
                good.structSize = static_cast<int32_t>(sizeof(XnBytes));
                XN_CHECK_STATUS(XnProject_Write(&base, nullptr, arena, &good));
                XN_REQUIRE_TRUE(good.bytes > 0);
                XnProjectLoad load;
                memset(&load, 0, sizeof(load));
                load.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
                XN_CHECK_STATUS(XnProject_Read(good.data, good.bytes, nullptr, arena, &load));
                XN_CHECK_EQ(load.project.nMachines, 1);
                XN_CHECK_EQ(load.project.nTools, 1);
                XN_CHECK_EQ(load.project.nOperations, 1);
                XN_REQUIRE_TRUE(load.project.machines != nullptr);
                XN_REQUIRE_TRUE(load.project.tools != nullptr);
                XN_REQUIRE_TRUE(load.project.operations != nullptr);
                {
                    double got = load.project.machines[0].spindle.powerKw;
                    double want = 15.0;
                    XN_CHECK_TRUE(memcmp(&got, &want, sizeof(double)) == 0);
                    got = load.project.tools[0].dia;
                    want = 10.0;
                    XN_CHECK_TRUE(memcmp(&got, &want, sizeof(double)) == 0);
                    got = load.project.operations[0].stockAllow;
                    want = 0.5;
                    XN_CHECK_TRUE(memcmp(&got, &want, sizeof(double)) == 0);
                }
            }

            /* ② 三族 × 十个浮点承载 × {`NaN`, `+Inf`, `-Inf`} ⇒ 读端**必须拒**：
             *   码 `XN_BAD_PARAM`、**出参逐字节未改写**、诊断分类 = 记录非法。 */
            for (int32_t which = 0; which < 10; ++which) {
                for (int32_t b = 0; b < 3; ++b) {
                    XnProjectMachine m2 = mach;
                    XnProjectTool t2 = tool;
                    XnProjectOperation o2 = op;
                    XnProjectParam p2 = prm;
                    o2.params = &p2;
                    switch (which) {
                        case 0: m2.spindle.powerKw = kBad[b]; break;      // 机床·主轴功率
                        case 1: m2.wcs.shift[1] = kBad[b]; break;           // 机床·工件系偏置
                        case 2: m2.chain.joints[0].minT = kBad[b]; break;  // 机床·关节行程
                        case 3: m2.limit.accel[3] = kBad[b]; break;        // 机床·限位加速度
                        case 4: m2.feedOverride = kBad[b]; break;          // 机床·进给倍率
                        case 5: m2.wcs.frame.origin.x = kBad[b]; break;    // 机床·工件系原点
                        case 6: t2.dia = kBad[b]; break;                    // 刀具·直径
                        case 7: o2.stockAllow = kBad[b]; break;            // 工序·留量
                        case 8: p2.num = kBad[b]; break;                    // 工序·参数数值
                        default: p2.vec[1] = kBad[b]; break;               // 工序·参数向量
                    }
                    XnProject bad = base;
                    bad.machines = &m2;
                    bad.tools = &t2;
                    bad.operations = &o2;

                    XnBytes badBytes;
                    memset(&badBytes, 0x5A, sizeof(badBytes));
                    badBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
                    badBytes.bytes = 777;                       // 哨兵
                    const XnBytes bytesBefore = badBytes;
                    const int64_t arenaBefore = XnArena_Bytes(arena);
                    /* ⚠️ **rev9（W106）起写端对称**：W100 时写端**原样写出** ⇒ 这里
                     *   写得出"坏文件"（读端随后才拒）；rev9 把同一判据搬到**校验
                     *   入口** ⇒ `XnProject_Write` 写盘前**必先**调
                     *   `XnProject_Validate` ⇒ **写不进去** ⇒ "写成功却读不回来"的
                     *   **自相矛盾**状态**不再存在**。
                     *   ⇒ 读回路径的覆盖改由**字节补丁**造"外来"坏文件完成
                     *   （⑪-b-12）。码 `XN_BAD_PARAM`（与读回路径**同码**）、
                     *   **出参逐字节未改写**、Arena **未分配**。 */
                    XN_CHECK_STATUS_EQ(XnProject_Write(&bad, nullptr, arena, &badBytes),
                                       XN_BAD_PARAM);
                    XN_CHECK_TRUE(memcmp(&badBytes, &bytesBefore, sizeof(badBytes)) == 0);
                    XN_CHECK_EQ(XnArena_Bytes(arena), arenaBefore);
                }
            }

            /* ③ **反向判据**（防过度校验 ⇒ 防误拒合法调用方）：
             *   ① **装夹族（`XnProjectSetup` 的 `stockSize`）带 `NaN`** ⇒
             *      **rev9（W106）起也被拒**：W100 只授权三族 ⇒ 装夹族**维持原样**
             *      （待裁项 ⑩）；本波把**装夹族**一并纳入 ⇒ 读 / 校验 / 写三条
             *      路径**同口径**（写端**拒写**、读端**解码即拒**）。
             *   ② **合法但"看起来非法"的值域**（`0` / 负数）⇒ **不得被拒**
             *      （只判非有限，不判值域）。 */
            {
                XnProjectSetup stp;
                memset(&stp, 0, sizeof(stp));
                stp.structSize = static_cast<int32_t>(sizeof(XnProjectSetup));
                stp.id = 41;
                stp.machineId = -1;                         // 无机床（-1 = 无，合法）
                stp.partId = -1;
                stp.seq = 1;
                stp.stockType = XN_STOCK_BLOCK;
                stp.name = "S1";
                stp.stockSolidId = -1;
                stp.fixtureSolidId = -1;
                stp.stockSize.x = kNan;                     // 装夹族：**rev9 起也判**
                stp.fixtureClearance.y = 0.0;
                XnProject withSetup = base;
                withSetup.nSetups = 1;
                withSetup.setups = &stp;

                /* ① 装夹族带 `NaN` ⇒ 校验入口与写入口**各自**拒（`XN_BAD_PARAM`）。 */
                XnProjectDiag sdiag;
                memset(&sdiag, 0x5A, sizeof(sdiag));
                sdiag.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
                const XnProjectDiag sdiagBefore = sdiag;
                XN_CHECK_STATUS_EQ(XnProject_Validate(&withSetup, nullptr, &sdiag),
                                   XN_BAD_PARAM);
                XN_CHECK_TRUE(memcmp(&sdiag, &sdiagBefore, sizeof(sdiag)) == 0);
                XnBytes sb;
                memset(&sb, 0x5A, sizeof(sb));
                sb.structSize = static_cast<int32_t>(sizeof(XnBytes));
                sb.bytes = 777;                              // 哨兵
                const XnBytes sbBefore = sb;
                const int64_t arenaBefore = XnArena_Bytes(arena);
                XN_CHECK_STATUS_EQ(XnProject_Write(&withSetup, nullptr, arena, &sb),
                                   XN_BAD_PARAM);
                XN_CHECK_TRUE(memcmp(&sb, &sbBefore, sizeof(sb)) == 0);
                XN_CHECK_EQ(XnArena_Bytes(arena), arenaBefore);

                /* ② 值域合法（`0` / 负数）⇒ 三族仍读得进来。 */
                XnProjectMachine m3 = mach;
                m3.feedOverride = 0.0;                      // 0 = 合法
                m3.rapidOverride = -1.0;                    // 负数 = 合法（本波不判值域）
                XnProjectTool t3 = tool;
                t3.dia = 0.0;                               // 0 = 合法
                XnProjectOperation o3 = op;
                o3.stockAllow = -0.5;                       // 负数 = 合法
                XnProject legal = base;
                legal.machines = &m3;
                legal.tools = &t3;
                legal.operations = &o3;
                XnBytes lb;
                memset(&lb, 0, sizeof(lb));
                lb.structSize = static_cast<int32_t>(sizeof(XnBytes));
                XN_CHECK_STATUS(XnProject_Write(&legal, nullptr, arena, &lb));
                XN_REQUIRE_TRUE(lb.bytes > 0);
                XnProjectLoad lload;
                memset(&lload, 0, sizeof(lload));
                lload.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
                XN_CHECK_STATUS(XnProject_Read(lb.data, lb.bytes, nullptr, arena, &lload));
                XN_CHECK_EQ(lload.project.nMachines, 1);
                XN_CHECK_EQ(lload.project.nTools, 1);
                XN_CHECK_EQ(lload.project.nOperations, 1);
            }
            XN_NOTE("0.2.0 第 10 项（前半）实测：机床/刀具/工序三族的浮点承载带 NaN/±Inf ⇒ "
                    "写端已对称拒写（XN_BAD_PARAM，出参逐字节未改写、Arena 未分配）；"
                    "合法值域（0/负数）仍读得进来");
        }

        /* ⑪-b-11 **0.2.0 第 10 项（后半）：写端对称 + 装夹族并入**（W106）——
         *   W100 已让**读回路径**拒非有限（机床 / 刀具 / 工序三族），但**写端仍原样
         *   写出** ⇒ 引擎仍能写出"**自己读不回来**"的工程文件 ⇒ **写成功却读失败**
         *   的**自相矛盾**状态仍在（W74 裁决 ① 同形）。
         *   ⇒ 同一判据（位级 `IsFiniteF64`，与读回路径**同口径**）搬到**校验入口**
         *   `XnProject_Validate`；`XnProject_Write` 写盘前**必先**调它 ⇒ **写端自动
         *   对称**（"写不进去" ⇒ 不再存在"写成功却读不回来"）。
         *   ① **四族**（机床 / 刀具 / 工序 / **装夹**）各取若干承载置 `NaN` / `±Inf`
         *      ⇒ 校验入口与写入口**各自**报 **`XN_BAD_PARAM`**（与读回路径**同码**）、
         *      `diag` 与出参**逐字节未改写**、Arena **未分配**；
         *   ② **反向判据**：`0` / 负值 ⇒ **不拒**（只判非有限，不判值域）；
         *   ③ **合法路径逐位不变**（D-93）：四族全有限的工程照常写 / 照常读，
         *      浮点**逐位相同**。 */
        {
            const double kNan = std::numeric_limits<double>::quiet_NaN();
            const double kInf = std::numeric_limits<double>::infinity();
            const double kBad[3] = { kNan, kInf, -kInf };

            /* 造一条**四族齐全**的自洽工程：1 机床 + 1 刀 + 1 装夹 + 1 工序（带 1 参数）。 */
            XnProjectMachine mach;
            memset(&mach, 0, sizeof(mach));
            mach.structSize = static_cast<int32_t>(sizeof(XnProjectMachine));
            mach.id = 11;
            mach.settleTimeMs = 100;
            mach.name = "M1";
            mach.chain.nJoints = 3;
            mach.chain.kin = XN_KIN_3AXIS;
            mach.spindle.rpmMin = 1000;
            mach.spindle.rpmMax = 8000;
            mach.spindle.powerKw = 15.0;
            mach.spindle.torqueNm = 80.0;
            mach.feedOverride = 1.0;
            mach.rapidOverride = 1.0;

            XnProjectTool tool;
            memset(&tool, 0, sizeof(tool));
            tool.structSize = static_cast<int32_t>(sizeof(XnProjectTool));
            tool.id = 21;
            tool.number = 1;
            tool.gauge = 1;
            tool.kind = XN_TOOL_MILL;
            tool.geom = XN_GEOM_FLAT;
            tool.name = "T1";
            tool.dia = 10.0;
            tool.cornerR = 0.5;
            tool.fluteLen = 20.0;
            tool.fluteZ = 3.0;
            tool.shankDia = 6.0;
            tool.fluteToHolder = 25.0;
            tool.fluteRake = 0.0;
            tool.fluteHelix = 30.0;
            tool.wearR = 0.0;
            tool.maxVc = 120.0;
            tool.maxFz = 0.05;
            tool.maxAe = 2.0;
            tool.maxAp = 5.0;
            tool.balance = 0.0;

            XnProjectSetup stp;
            memset(&stp, 0, sizeof(stp));
            stp.structSize = static_cast<int32_t>(sizeof(XnProjectSetup));
            stp.id = 41;
            stp.machineId = mach.id;                         // 引用闭合
            stp.partId = -1;
            stp.seq = 1;
            stp.stockType = XN_STOCK_BLOCK;
            stp.name = "S1";
            stp.stockSolidId = -1;
            stp.fixtureSolidId = -1;
            stp.stockSize.x = 100.0;
            stp.stockSize.y = 80.0;
            stp.stockSize.z = 40.0;
            stp.fixtureClearance.x = 2.0;
            stp.fixtureClearance.y = 2.0;
            stp.fixtureClearance.z = 2.0;

            XnProjectParam prm;
            memset(&prm, 0, sizeof(prm));
            prm.structSize = static_cast<int32_t>(sizeof(XnProjectParam));
            prm.type = XN_PROJPARAM_REAL;
            prm.key = "stepdown";
            prm.text = nullptr;
            prm.num = 1.5;
            prm.refId = -1;
            prm.vec[0] = 0.5;
            prm.vec[1] = 0.0;
            prm.vec[2] = 0.0;

            XnProjectOperation op;
            memset(&op, 0, sizeof(op));
            op.structSize = static_cast<int32_t>(sizeof(XnProjectOperation));
            op.id = 31;
            op.groupId = -1;                                // 无工序组（-1 = 无，合法）
            op.toolId = tool.id;                            // 引用闭合
            op.number = 1;
            op.seq = 1;
            op.enabled = 1;
            op.simulated = 0;
            op.stockAllow = 0.5;
            op.strategyVersion = 1;
            op.strategy = "profile";
            op.comment = nullptr;
            op.nParams = 1;
            op.params = &prm;

            XnProject base;
            memset(&base, 0, sizeof(base));
            base.structSize = static_cast<int32_t>(sizeof(XnProject));
            base.meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
            base.meta.versionMajor = 1;
            base.meta.versionMinor = 0;
            base.meta.unit = XN_UNIT_MM;
            base.meta.feedUnit = XN_UNIT_MM_MIN;
            base.meta.strategyVersion = 1;
            base.nMachines = 1;
            base.machines = &mach;
            base.nTools = 1;
            base.tools = &tool;
            base.nSetups = 1;
            base.setups = &stp;
            base.nOperations = 1;
            base.operations = &op;

            /* ① 四族 × 承载 × {`NaN`, `+Inf`, `-Inf`} ⇒ 校验入口与写入口**各自**拒。 */
            /* 承载清单（族 → 字段）：机床·主轴功率 / 机床·工件系偏置 / 机床·关节
             *   行程 / 机床·限位加速度 / 机床·进给倍率 / 机床·工件系原点 /
             *   刀具·直径 / 工序·留量 / 工序·参数数值 / 工序·参数向量 /
             *   **装夹·毛坯尺寸** / **装夹·夹具间隙** / **装夹·毛坯坐标系原点**。 */
            for (int32_t carrier = 0; carrier < 13; ++carrier) {
                for (int32_t b = 0; b < 3; ++b) {
                    XnProjectMachine m2 = mach;
                    XnProjectTool t2 = tool;
                    XnProjectOperation o2 = op;
                    XnProjectParam p2 = prm;
                    XnProjectSetup s2 = stp;
                    o2.params = &p2;
                    switch (carrier) {
                        case 0: m2.spindle.powerKw = kBad[b]; break;      // 机床·主轴功率
                        case 1: m2.wcs.shift[1] = kBad[b]; break;           // 机床·工件系偏置
                        case 2: m2.chain.joints[0].minT = kBad[b]; break;  // 机床·关节行程
                        case 3: m2.limit.accel[3] = kBad[b]; break;        // 机床·限位加速度
                        case 4: m2.feedOverride = kBad[b]; break;          // 机床·进给倍率
                        case 5: m2.wcs.frame.origin.x = kBad[b]; break;    // 机床·工件系原点
                        case 6: t2.dia = kBad[b]; break;                    // 刀具·直径
                        case 7: o2.stockAllow = kBad[b]; break;            // 工序·留量
                        case 8: p2.num = kBad[b]; break;                    // 工序·参数数值
                        case 9: p2.vec[1] = kBad[b]; break;                // 工序·参数向量
                        case 10: s2.stockSize.x = kBad[b]; break;           // 装夹·毛坯尺寸
                        case 11: s2.fixtureClearance.y = kBad[b]; break;   // 装夹·夹具间隙
                        default: s2.stockFrame.origin.z = kBad[b]; break;   // 装夹·毛坯系原点
                    }
                    XnProject bad = base;
                    bad.machines = &m2;
                    bad.tools = &t2;
                    bad.operations = &o2;
                    bad.setups = &s2;

                    /* 校验入口：`XN_BAD_PARAM`（与读回路径**同码**）+ `diag`
                     *   **逐字节未改写**（铁律 ①：失败路径不改写调用方出参）。 */
                    XnProjectDiag bDiag;
                    memset(&bDiag, 0x5A, sizeof(bDiag));
                    bDiag.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
                    const XnProjectDiag diagBefore = bDiag;
                    XN_CHECK_STATUS_EQ(XnProject_Validate(&bad, nullptr, &bDiag),
                                       XN_BAD_PARAM);
                    XN_CHECK_TRUE(memcmp(&bDiag, &diagBefore, sizeof(bDiag)) == 0);

                    /* 写入口：**同一码**、出参**逐字节未改写**、Arena **未分配**
                     *   （拒绝**早于任何分配与落笔** ⇒ "写不进去"）。 */
                    XnBytes bBytes;
                    memset(&bBytes, 0x5A, sizeof(bBytes));
                    bBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
                    bBytes.bytes = 777;                        // 哨兵
                    const XnBytes bytesBefore = bBytes;
                    const int64_t arenaBefore = XnArena_Bytes(arena);
                    XN_CHECK_STATUS_EQ(XnProject_Write(&bad, nullptr, arena, &bBytes),
                                       XN_BAD_PARAM);
                    XN_CHECK_TRUE(memcmp(&bBytes, &bytesBefore, sizeof(bBytes)) == 0);
                    XN_CHECK_EQ(XnArena_Bytes(arena), arenaBefore);
                }
            }

            /* ② **反向判据**（防过度校验 ⇒ 防误拒合法调用方）：`0` 与负值是**合法**
             *   值域 ⇒ **不得被拒**（只判非有限，不判值域）。 */
            {
                XnProjectMachine m3 = mach;
                m3.feedOverride = 0.0;                       // 0 = 合法
                m3.rapidOverride = -1.0;                     // 负数 = 合法
                XnProjectTool t3 = tool;
                t3.dia = 0.0;                                // 0 = 合法
                t3.wearR = -0.5;                             // 负数 = 合法
                XnProjectOperation o3 = op;
                o3.stockAllow = -0.5;                        // 负数 = 合法
                XnProjectParam p3 = prm;
                p3.num = 0.0;                               // 0 = 合法
                p3.vec[1] = -1.0;                           // 负数 = 合法
                o3.params = &p3;
                XnProjectSetup s3 = stp;
                s3.stockSize.x = 0.0;                       // 0 = 合法
                s3.fixtureClearance.y = -1.0;               // 负数 = 合法
                XnProject legal = base;
                legal.machines = &m3;
                legal.tools = &t3;
                legal.operations = &o3;
                legal.setups = &s3;

                XnProjectDiag oDiag;
                memset(&oDiag, 0, sizeof(oDiag));
                oDiag.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
                XN_CHECK_STATUS_EQ(XnProject_Validate(&legal, nullptr, &oDiag), XN_OK);
                XnBytes oBytes;
                memset(&oBytes, 0, sizeof(oBytes));
                oBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
                XN_CHECK_STATUS(XnProject_Write(&legal, nullptr, arena, &oBytes));
                XN_REQUIRE_TRUE(oBytes.bytes > 0);
                XnProjectLoad oLoad;
                memset(&oLoad, 0, sizeof(oLoad));
                oLoad.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
                XN_CHECK_STATUS(XnProject_Read(oBytes.data, oBytes.bytes, nullptr, arena,
                                               &oLoad));
                XN_CHECK_EQ(oLoad.project.nSetups, 1);
            }

            /* ③ **合法路径逐位不变**（D-93）：四族全有限的工程照常写、照常读，
             *   四族的浮点承载**逐位相同**（守卫是纯判据 ⇒ 不扰动合法写入）。 */
            {
                XnBytes good;
                memset(&good, 0, sizeof(good));
                good.structSize = static_cast<int32_t>(sizeof(XnBytes));
                XN_CHECK_STATUS(XnProject_Write(&base, nullptr, arena, &good));
                XN_REQUIRE_TRUE(good.bytes > 0);
                XnProjectLoad load;
                memset(&load, 0, sizeof(load));
                load.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
                XN_CHECK_STATUS(XnProject_Read(good.data, good.bytes, nullptr, arena, &load));
                XN_CHECK_EQ(load.project.nMachines, 1);
                XN_CHECK_EQ(load.project.nTools, 1);
                XN_CHECK_EQ(load.project.nSetups, 1);
                XN_CHECK_EQ(load.project.nOperations, 1);
                XN_REQUIRE_TRUE(load.project.machines != nullptr);
                XN_REQUIRE_TRUE(load.project.tools != nullptr);
                XN_REQUIRE_TRUE(load.project.setups != nullptr);
                XN_REQUIRE_TRUE(load.project.operations != nullptr);
                {
                    double got = load.project.machines[0].spindle.powerKw;
                    double want = 15.0;
                    XN_CHECK_TRUE(memcmp(&got, &want, sizeof(double)) == 0);
                    got = load.project.tools[0].dia;
                    want = 10.0;
                    XN_CHECK_TRUE(memcmp(&got, &want, sizeof(double)) == 0);
                    got = load.project.setups[0].stockSize.x;
                    want = 100.0;
                    XN_CHECK_TRUE(memcmp(&got, &want, sizeof(double)) == 0);
                    got = load.project.operations[0].stockAllow;
                    want = 0.5;
                    XN_CHECK_TRUE(memcmp(&got, &want, sizeof(double)) == 0);
                }
            }
            XN_NOTE("0.2.0 第 10 项（后半）实测：四族（机床/刀具/工序/装夹）承载带 "
                    "NaN/±Inf ⇒ 校验入口与写入口均报 XN_BAD_PARAM，diag 与出参逐字节"
                    "未改写、Arena 未分配；0 与负值仍合法；合法路径逐位不变");
        }

        /* ⑪-b-12 **读回路径仍然拒**（W100 的成果**不得因写端对称而失去覆盖**）——
         *   写端拒写 ⇒ 引擎**再也造不出**"自己读不回来"的工程文件 ⇒ 读回路径的
         *   非有限拒绝**无法**再用 `XnProject_Write` 造坏文件。
         *   ⇒ 本块用**字节补丁**造一条"**外来**"的坏工程文件（模拟别的工具写出的
         *   文件）：① 写一条**合法**工程（两个字段放**唯一标记值**）⇒ ② 解析容器、
         *   取出目标段的**载荷** ⇒ ③ 在载荷里把标记值的**字节**就地改成 `NaN` ⇒
         *   ④ 用 `XnFormat_Build` **重算段 CRC 与头 CRC** ⇒ ⑤ 读端必须拒
         *   （`XN_BAD_PARAM`）且 `out->project` **逐字节未改写**。
         *   两族各来一次：**机床**（W100 已覆盖）与**装夹**（rev9 新纳入）。 */
        {
            const double kNan = std::numeric_limits<double>::quiet_NaN();
            const double kMarkMach = 1234.5678;   // 唯一标记（字节模式唯一）
            const double kMarkSetup = 321.125;     // 唯一标记

            XnProjectMachine mach;
            memset(&mach, 0, sizeof(mach));
            mach.structSize = static_cast<int32_t>(sizeof(XnProjectMachine));
            mach.id = 11;
            mach.name = "M1";
            mach.chain.nJoints = 3;
            mach.chain.kin = XN_KIN_3AXIS;
            mach.spindle.rpmMin = 1000;
            mach.spindle.rpmMax = 8000;
            mach.spindle.powerKw = kMarkMach;     // ← 标记
            mach.spindle.torqueNm = 80.0;
            mach.feedOverride = 1.0;
            mach.rapidOverride = 1.0;

            XnProjectSetup stp;
            memset(&stp, 0, sizeof(stp));
            stp.structSize = static_cast<int32_t>(sizeof(XnProjectSetup));
            stp.id = 41;
            stp.machineId = mach.id;
            stp.partId = -1;
            stp.seq = 1;
            stp.stockType = XN_STOCK_BLOCK;
            stp.name = "S1";
            stp.stockSolidId = -1;
            stp.fixtureSolidId = -1;
            stp.stockSize.x = kMarkSetup;         // ← 标记
            stp.stockSize.y = 80.0;
            stp.stockSize.z = 40.0;

            XnProject proj;
            memset(&proj, 0, sizeof(proj));
            proj.structSize = static_cast<int32_t>(sizeof(XnProject));
            proj.meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
            proj.meta.versionMajor = 1;
            proj.meta.versionMinor = 0;
            proj.meta.unit = XN_UNIT_MM;
            proj.meta.feedUnit = XN_UNIT_MM_MIN;
            proj.meta.strategyVersion = 1;
            proj.nMachines = 1;
            proj.machines = &mach;
            proj.nSetups = 1;
            proj.setups = &stp;

            /* ① 写一条**合法**工程（此时一切有限 ⇒ 写端放行）。 */
            XnBytes good;
            memset(&good, 0, sizeof(good));
            good.structSize = static_cast<int32_t>(sizeof(XnBytes));
            XN_CHECK_STATUS(XnProject_Write(&proj, nullptr, arena, &good));
            XN_REQUIRE_TRUE(good.bytes > 0);

            /* ② 解析容器 ⇒ 取八段载荷。 */
            XnFormatView view;
            memset(&view, 0, sizeof(view));
            view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
            XN_CHECK_STATUS(XnFormat_Parse(good.data, good.bytes, nullptr, arena, &view));

            const uint32_t tags[8] = { ProjectTag("META"), ProjectTag("RESRC"),
                                       ProjectTag("MACH"), ProjectTag("TOOL"),
                                       ProjectTag("SETUP"), ProjectTag("GROUP"),
                                       ProjectTag("OPER"), ProjectTag("PATH") };
            XnFormatSegment segs[8];
            memset(segs, 0, sizeof(segs));
            for (int32_t i = 0; i < 8; ++i) {
                const uint8_t* sec = nullptr;
                int64_t secBytes = 0;
                XN_CHECK_STATUS(XnFormat_Section(&view, tags[i], &sec, &secBytes));
                segs[i].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
                segs[i].tag = tags[i];
                segs[i].flags = 0;
                segs[i].data = sec;
                segs[i].bytes = secBytes;
            }

            /* ③ 打补丁：把目标段里的标记值就地改成 `NaN`（**两族各做一份**——
             *   读端按段序解码 ⇒ 若同一份文件里两族都坏，**先坏的那族**会先被拒
             *   ⇒ 后一族**测不到** ⇒ 必须拆成两份独立的外来文件）。 */
            const int32_t kMachSeg = 2;
            const int32_t kSetupSeg = 4;
            const uint8_t* machOrig = segs[kMachSeg].data;
            const uint8_t* setupOrig = segs[kSetupSeg].data;

            /* ③-a 机床族：标记值 → `NaN`（SETUP 段保持**原样**）。 */
            XnBytes badMach;
            {
                uint8_t* copy = nullptr;
                XN_CHECK_STATUS(XnArena_Alloc(arena, segs[kMachSeg].bytes, 1,
                                              reinterpret_cast<void**>(&copy)));
                XN_REQUIRE_TRUE(copy != nullptr);
                memcpy(copy, segs[kMachSeg].data, static_cast<size_t>(segs[kMachSeg].bytes));
                const int64_t off = FindLeF64(copy, segs[kMachSeg].bytes, kMarkMach);
                XN_REQUIRE_TRUE(off >= 0);
                PutLeF64(copy + off, kNan);
                segs[kMachSeg].data = copy;
                /* ④ 重算段 CRC 与头 CRC ⇒ 得到一条"外来"的坏工程文件。 */
                memset(&badMach, 0, sizeof(badMach));
                badMach.structSize = static_cast<int32_t>(sizeof(XnBytes));
                XN_CHECK_STATUS(XnFormat_Build(segs, 8, nullptr, arena, &badMach));
                XN_REQUIRE_TRUE(badMach.bytes > 0);
                segs[kMachSeg].data = machOrig;   // 复位（下一份文件机床段保持原样）
            }

            /* ③-b 装夹族（rev9 新纳入）：标记值 → `NaN`（MACH 段保持**原样**）。 */
            XnBytes badSetup;
            {
                uint8_t* copy = nullptr;
                XN_CHECK_STATUS(XnArena_Alloc(arena, segs[kSetupSeg].bytes, 1,
                                              reinterpret_cast<void**>(&copy)));
                XN_REQUIRE_TRUE(copy != nullptr);
                memcpy(copy, segs[kSetupSeg].data, static_cast<size_t>(segs[kSetupSeg].bytes));
                const int64_t off = FindLeF64(copy, segs[kSetupSeg].bytes, kMarkSetup);
                XN_REQUIRE_TRUE(off >= 0);
                PutLeF64(copy + off, kNan);
                segs[kSetupSeg].data = copy;
                memset(&badSetup, 0, sizeof(badSetup));
                badSetup.structSize = static_cast<int32_t>(sizeof(XnBytes));
                XN_CHECK_STATUS(XnFormat_Build(segs, 8, nullptr, arena, &badSetup));
                XN_REQUIRE_TRUE(badSetup.bytes > 0);
                segs[kSetupSeg].data = setupOrig;   // 复位
            }

            /* ⑤ 读端必须拒（`XN_BAD_PARAM`）+ `out->project` **逐字节未改写**
             *   + 诊断分类 = 记录非法。 */
            {
                XnProjectLoad load;
                memset(&load, 0x5A, sizeof(load));
                load.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
                const XnProject projBefore = load.project;
                XN_CHECK_STATUS_EQ(XnProject_Read(badMach.data, badMach.bytes, nullptr, arena,
                                                   &load),
                                   XN_BAD_PARAM);
                XN_CHECK_TRUE(memcmp(&load.project, &projBefore, sizeof(XnProject)) == 0);
                XN_CHECK_EQ(load.diag.fault, XN_IOFAULT_MALFORMED);
            }
            {
                XnProjectLoad load;
                memset(&load, 0x5A, sizeof(load));
                load.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
                const XnProject projBefore = load.project;
                XN_CHECK_STATUS_EQ(XnProject_Read(badSetup.data, badSetup.bytes, nullptr, arena,
                                                   &load),
                                   XN_BAD_PARAM);
                XN_CHECK_TRUE(memcmp(&load.project, &projBefore, sizeof(XnProject)) == 0);
                XN_CHECK_EQ(load.diag.fault, XN_IOFAULT_MALFORMED);
            }
            XN_NOTE("字节补丁造出的两条外来坏文件（机床族 / 装夹族各一份）⇒ 读端均报 "
                    "XN_BAD_PARAM，out->project 逐字节未改写");
        }

        /* ⑪-c CL 文本导入：宿主收紧 `maxBytes = 16` ⇒ 必须被拒。 */
        XnToolpath* clTp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &clTp));
        XN_REQUIRE_TRUE(clTp != nullptr);
        for (int32_t i = 0; i < 2; ++i) {
            XnMove mv;
            memset(&mv, 0, sizeof(mv));
            mv.structSize = static_cast<int32_t>(sizeof(XnMove));
            mv.kind = XN_MOVE_FEED;
            mv.tool = 1;
            mv.pt = XnVec3{1.0 * static_cast<double>(i), 2.0, 3.0};
            mv.axis = XnAxis{0.0, 0.0, 1.0};
            mv.feed = 100.0;
            mv.speedMode = XN_SPEED_RPM;
            mv.rpm = 3000.0;
            mv.comp = XN_COMP_OFF;
            mv.link = XN_LINK_NONE;
            XN_CHECK_STATUS(XnToolpath_Push(clTp, &mv));
        }
        XnClOpts clOpts;
        memset(&clOpts, 0, sizeof(clOpts));
        clOpts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
        clOpts.form = XN_CL_FORM_TEXT;
        clOpts.maxBytes = 0;      // "<= 0" = 引擎默认 1 GiB
        clOpts.maxMoves = 0;      // "<= 0" = 引擎默认 1e8
        XnClResult clText;
        memset(&clText, 0, sizeof(clText));
        clText.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(clTp, &clOpts, arena, &clText));
        XN_REQUIRE_TRUE(clText.bytes > 16);     // 文本远大于 16 字节

        /* ⑪-c-1 合法路径：默认上限 ⇒ 文本导入成功（2 条 Move）。 */
        XnClResult clImpOk;
        memset(&clImpOk, 0, sizeof(clImpOk));
        clImpOk.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Import(reinterpret_cast<const uint8_t*>(clText.text), clText.bytes,
                                     &clOpts, arena, &clImpOk));
        XN_CHECK_EQ(clImpOk.nMoves, 2);

        /* ⑪-c-2 缺口③：宿主收紧 `maxBytes = 16` ⇒ 文本导入必须被拒。
         *   失败路径**不写** `text` / `data` / `toolpath`（入口先把结果清零，
         *   那是既有契约；此处断言"内容字段仍为空"，不是"哨兵 777 还在"）。 */
        XnClOpts clTight = clOpts;
        clTight.maxBytes = 16;
        XnClResult clImpTight;
        memset(&clImpTight, 0, sizeof(clImpTight));
        clImpTight.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS_EQ(XnCl_Import(reinterpret_cast<const uint8_t*>(clText.text), clText.bytes,
                                        &clTight, arena, &clImpTight),
                           XN_IO_LIMIT);
        XN_CHECK_EQ(clImpTight.nMoves, 0);
        XN_CHECK_TRUE(clImpTight.toolpath == nullptr);
        XN_CHECK_TRUE(clImpTight.text == nullptr);
        XN_CHECK_EQ(clImpTight.fault, XN_IOFAULT_LIMIT);
        XN_CHECK_EQ(clTight.maxBytes, 16);                 // 入参未被就地改写
    }

    /* ── ⑫ 合法路径**逐位不变** + 入参未被改写（rev3）─────────────────────
     *   "宿主可收紧"不得反过来伤害**不触发上限**的合法路径：传一个**宽松**的
     *   上限（大于实际用量）⇒ 结果必须与默认路径**逐字节相同**；且读路径
     *   **不得就地改写**宿主的 `limits` / `opts`，也**不得改写**输入字节。 */
    {
        /* ⑫-a 归档：宽松 `maxRecords` ⇒ 与默认路径的读出结果**逐字段相同**。 */
        XnFormatLimits arcLoose;
        memset(&arcLoose, 0, sizeof(arcLoose));
        arcLoose.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        arcLoose.maxRecords = 1000;                        // 宽松（归档只有 2 条记录）
        XnArchiveContent arcLooseOut;
        memset(&arcLooseOut, 0, sizeof(arcLooseOut));
        arcLooseOut.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
        XnArchiveContent arcDefOut;
        memset(&arcDefOut, 0, sizeof(arcDefOut));
        arcDefOut.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
        /* 用同一段归档字节（重造一份，避免依赖上一块的局部变量）。 */
        const int32_t kMarkBytes = 32;
        const int32_t kContentBytes = 4 + 2 * kMarkBytes + 4;
        uint8_t content[kContentBytes];
        memset(content, 0, sizeof(content));
        PutLe32(content + 0, 2u);
        PutLe64(content + 4, 1u);
        PutLe64(content + 12, static_cast<uint64_t>(-1));
        PutLe32(content + 20, static_cast<uint32_t>(XN_ARCHREC_SNAPSHOT));
        PutLe64(content + 4 + kMarkBytes, 2u);
        PutLe64(content + 4 + kMarkBytes + 8, 1u);
        PutLe32(content + 4 + 2 * kMarkBytes, 0u);
        XnArchiveMeta meta2;
        memset(&meta2, 0, sizeof(meta2));
        meta2.structSize = static_cast<int32_t>(sizeof(XnArchiveMeta));
        meta2.versionMajor = 1;
        meta2.versionMinor = 0;
        meta2.baseMarkId = 1;
        meta2.nMarks = 2;
        meta2.nOps = 0;
        meta2.createdUnixMs = 1700000000000ll;
        XnArchivePayload pay2;
        memset(&pay2, 0, sizeof(pay2));
        pay2.structSize = static_cast<int32_t>(sizeof(XnArchivePayload));
        pay2.data = content;
        pay2.bytes = kContentBytes;
        XnBytes arc2;
        memset(&arc2, 0, sizeof(arc2));
        arc2.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS(XnArchive_Write(&meta2, &pay2, nullptr, arena, &arc2));
        uint8_t arcCopy[512];
        XN_REQUIRE_TRUE(arc2.bytes <= 512);
        memcpy(arcCopy, arc2.data, static_cast<size_t>(arc2.bytes));
        XN_CHECK_STATUS(XnArchive_Read(arc2.data, arc2.bytes, nullptr, arena, &arcDefOut));
        XN_CHECK_STATUS(XnArchive_Read(arc2.data, arc2.bytes, &arcLoose, arena, &arcLooseOut));
        XN_CHECK_EQ(arcLooseOut.nMarks, arcDefOut.nMarks);
        XN_CHECK_EQ(arcLooseOut.marks[0].markId, arcDefOut.marks[0].markId);
        XN_CHECK_EQ(arcLooseOut.marks[1].parentMarkId, arcDefOut.marks[1].parentMarkId);
        XN_CHECK_EQ(arcLooseOut.payload.bytes, arcDefOut.payload.bytes);
        XN_CHECK_EQ(memcmp(arcLooseOut.payload.data, arcDefOut.payload.data,
                            static_cast<size_t>(arcDefOut.payload.bytes)),
                    0);
        XN_CHECK_EQ(memcmp(arcCopy, arc2.data, static_cast<size_t>(arc2.bytes)), 0);  // 输入未被改写
        XN_CHECK_EQ(arcLoose.maxRecords, 1000);                                      // 入参未被改写
    }
    {
        /* ⑫-b 工程文件：宽松 `maxStringBytes` ⇒ 读出结果与默认路径**逐字节相同**。 */
        XnProjectResource res;
        memset(&res, 0, sizeof(res));
        res.structSize = static_cast<int32_t>(sizeof(XnProjectResource));
        res.id = 1;
        res.relPath = "part-0001.stp";
        res.uri = nullptr;
        XnProject proj;
        memset(&proj, 0, sizeof(proj));
        proj.structSize = static_cast<int32_t>(sizeof(XnProject));
        proj.meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
        proj.meta.versionMajor = 1;
        proj.meta.versionMinor = 0;
        proj.meta.unit = XN_UNIT_MM;
        proj.meta.feedUnit = XN_UNIT_MM_MIN;
        proj.meta.strategyVersion = 1;
        proj.nResources = 1;
        proj.resources = &res;
        XnBytes projBytes;
        memset(&projBytes, 0, sizeof(projBytes));
        projBytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS(XnProject_Write(&proj, nullptr, arena, &projBytes));
        uint8_t projCopy[1024];
        XN_REQUIRE_TRUE(projBytes.bytes <= 1024);
        memcpy(projCopy, projBytes.data, static_cast<size_t>(projBytes.bytes));
        XnFormatLimits projLoose;
        memset(&projLoose, 0, sizeof(projLoose));
        projLoose.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        projLoose.maxStringBytes = 4096;                  // 宽松（串只有 13 字节）
        XnProjectLoad loadLoose;
        memset(&loadLoose, 0, sizeof(loadLoose));
        loadLoose.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
        XnProjectLoad loadDef;
        memset(&loadDef, 0, sizeof(loadDef));
        loadDef.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
        XN_CHECK_STATUS(XnProject_Read(projBytes.data, projBytes.bytes, nullptr, arena, &loadDef));
        XN_CHECK_STATUS(XnProject_Read(projBytes.data, projBytes.bytes, &projLoose, arena,
                                        &loadLoose));
        XN_CHECK_EQ(loadLoose.project.nResources, loadDef.project.nResources);
        XN_REQUIRE_TRUE(loadLoose.project.resources != nullptr);
        XN_REQUIRE_TRUE(loadDef.project.resources != nullptr);
        XN_CHECK_EQ(strlen(loadLoose.project.resources[0].relPath),
                    strlen(loadDef.project.resources[0].relPath));
        XN_CHECK_EQ(memcmp(loadLoose.project.resources[0].relPath,
                           loadDef.project.resources[0].relPath,
                           strlen(loadDef.project.resources[0].relPath) + 1),
                    0);
        XN_CHECK_EQ(memcmp(projCopy, projBytes.data, static_cast<size_t>(projBytes.bytes)), 0);
        XN_CHECK_EQ(projLoose.maxStringBytes, 4096);       // 入参未被改写
    }
    {
        /* ⑫-c CL：宽松 `maxBytes` ⇒ 导出的文本与默认路径**逐字节相同**，
         *   且宽松上限下的文本导入结果不变。 */
        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
        XN_REQUIRE_TRUE(tp != nullptr);
        XnMove mv;
        memset(&mv, 0, sizeof(mv));
        mv.structSize = static_cast<int32_t>(sizeof(XnMove));
        mv.kind = XN_MOVE_FEED;
        mv.tool = 1;
        mv.pt = XnVec3{1.0, 2.0, 3.0};
        mv.axis = XnAxis{0.0, 0.0, 1.0};
        mv.feed = 100.0;
        mv.speedMode = XN_SPEED_RPM;
        mv.rpm = 3000.0;
        mv.comp = XN_COMP_OFF;
        mv.link = XN_LINK_NONE;
        XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));

        XnClOpts defOpts;
        memset(&defOpts, 0, sizeof(defOpts));
        defOpts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
        defOpts.form = XN_CL_FORM_TEXT;
        XnClResult defText;
        memset(&defText, 0, sizeof(defText));
        defText.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(tp, &defOpts, arena, &defText));
        XN_REQUIRE_TRUE(defText.bytes > 0);

        XnClOpts looseOpts = defOpts;
        looseOpts.maxBytes = 1048576;                     // 宽松（文本远小于 1 MiB）
        XnClResult looseText;
        memset(&looseText, 0, sizeof(looseText));
        looseText.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(tp, &looseOpts, arena, &looseText));
        XN_CHECK_EQ(looseText.bytes, defText.bytes);
        XN_REQUIRE_TRUE(looseText.text != nullptr);
        XN_CHECK_EQ(memcmp(looseText.text, defText.text, static_cast<size_t>(defText.bytes)), 0);

        XnClResult looseImp;
        memset(&looseImp, 0, sizeof(looseImp));
        looseImp.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Import(reinterpret_cast<const uint8_t*>(defText.text), defText.bytes,
                                     &looseOpts, arena, &looseImp));
        XN_CHECK_EQ(looseImp.nMoves, 1);
        XN_CHECK_EQ(looseOpts.maxBytes, 1048576);          // 入参未被改写
        XN_CHECK_EQ(defOpts.maxBytes, 0);                  // 入参未被改写
    }

    /* ── ⑬ W83（D-109 ③）：CL 的**枚举字段越界** ⇒ 报错 + 内容通道未交出 ─────
     *   防的回归：`XnMove` 是**公共结构体**、宿主**可以**构造 ⇒ `kind` /
     *   `speedMode` / `arcPlane` / `arcSense` / `comp` / `link` 属**引擎外**的值
     *   ⇒ 引擎读它时编译器假定取值**必在枚举域内** ⇒ 越界值**一读即 UB**
     *   （UBSan：`load of value 99, which is not a valid value for type
     *   'XnMoveKind'`）⇒ "先读再判"的守卫**自身**成了缺陷（`ValidateMove` 判的
     *   正是这些字段 ⇒ 守卫自己就是第一个读越界值的地方）。
     *   **注入手法**：CL 二进制形态的记录是**定长字节** ⇒ 直接改字节（**不写
     *   `= 99`**——把越界的整数转成枚举**本身就是第二处 UB**）⇒ 造得出"货真价实
     *   的越界枚举对象"。
     *   **判据**：越界 ⇒ `XN_IO_MALFORMED`（**既有错误码，未变**）+ 定位通道给出
     *   记录下标与字节偏移 + **内容通道未交出**（`toolpath` / `data` / `text` 仍
     *   为空、`nMoves` / `bytes` 仍为 0 ⇒ 畸形记录**没有被静默收下**）。
     *   ⚠️ CL 的失败契约是"**入口先把结果清零**"（见 ⑪-c-2 的注记）⇒ 内容通道
     *   的断言是"**仍为空**"，不是"哨兵原样还在"。 */
    {
        /* 基线：一条合法的 FEED Move ⇒ 导出二进制（记录定长 ⇒ 偏移可算）。 */
        XnToolpath* clTp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &clTp));
        XnMove mv;
        memset(&mv, 0, sizeof(mv));
        mv.structSize = static_cast<int32_t>(sizeof(XnMove));
        mv.kind = XN_MOVE_FEED;
        mv.tool = 1;
        mv.pt = XnVec3{ 0.0, 0.0, 10.0 };
        mv.axis = XnVec3{ 0.0, 0.0, 1.0 };
        mv.feed = 100.0;
        mv.speedMode = XN_SPEED_RPM;
        mv.rpm = 3000.0;
        mv.comp = XN_COMP_OFF;
        mv.link = XN_LINK_NONE;
        XN_CHECK_STATUS(XnToolpath_Push(clTp, &mv));

        XnClOpts binOpts;
        memset(&binOpts, 0, sizeof(binOpts));
        binOpts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
        binOpts.form = XN_CL_FORM_BINARY;
        XnClResult binRes;
        memset(&binRes, 0, sizeof(binRes));
        binRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(clTp, &binOpts, arena, &binRes));
        XN_REQUIRE_TRUE(binRes.bytes > 16);
        XN_REQUIRE_TRUE(binRes.data != nullptr);

        /* 头部 16 字节；记录 168 字节；记录内 u[0..8] 为小端 u32。
         * 六个枚举字段在**记录内**的字节偏移：kind 0 / speedMode 8 / arcPlane 12 /
         * arcSense 16 / comp 20 / link 24。 */
        const int32_t kRecOff = 16;
        const int32_t kFieldOff[6] = { 0, 8, 12, 16, 20, 24 };
        const char* kFieldName[6] = { "kind", "speedMode", "arcPlane", "arcSense",
                                      "comp", "link" };
        const int32_t kBufMax = 512;

        /* ⑬-a **合法路径**：未改动的字节 ⇒ 导入成功（**逐位不变**的基线）。 */
        {
            XnClResult ok;
            memset(&ok, 0, sizeof(ok));
            ok.structSize = static_cast<int32_t>(sizeof(XnClResult));
            XN_CHECK_STATUS(XnCl_Import(binRes.data, binRes.bytes, &binOpts, arena, &ok));
            XN_CHECK_EQ(ok.nMoves, 1);
            XN_CHECK_TRUE(ok.toolpath != nullptr);
            XN_CHECK_EQ(ok.fault, XN_IOFAULT_OK);
        }

        /* ⑬-b 六个枚举字段逐一越界 ⇒ 同一错误码、同一失败路径（**不静默收下**）。 */
        for (int32_t f = 0; f < 6; ++f) {
            uint8_t bad[kBufMax];
            XN_REQUIRE_TRUE(binRes.bytes <= kBufMax);
            memcpy(bad, binRes.data, static_cast<size_t>(binRes.bytes));
            const uint32_t oob = 99u;          // 越界值（不在任何枚举的值域内）
            PutLe32(bad + kRecOff + kFieldOff[f], oob);   // **改字节**（不写 `= 99`）
            XnClResult res;
            memset(&res, 0, sizeof(res));
            res.structSize = static_cast<int32_t>(sizeof(XnClResult));
            const int32_t kSentinel = 0x5A5A5A5A;
            res.nMoves = kSentinel;            // 哨兵（入口会清零内容通道）
            res.bytes = kSentinel;
            XN_CHECK_STATUS_EQ(XnCl_Import(bad, binRes.bytes, &binOpts, arena, &res),
                               XN_IO_MALFORMED);
            XN_CHECK_EQ(res.fault, XN_IOFAULT_MALFORMED);
            XN_CHECK_EQ(res.moveIndex, 0);
            XN_CHECK_EQ(res.offset, kRecOff);
            XN_CHECK_EQ(res.nMoves, 0);       // 内容通道被清零 ⇒ 未交出刀路
            XN_CHECK_EQ(res.bytes, 0);
            XN_CHECK_TRUE(res.toolpath == nullptr);
            XN_CHECK_TRUE(res.data == nullptr);
            XN_CHECK_TRUE(res.text == nullptr);
            XN_NOTE("CL 枚举字段 %s 越界(99) ⇒ XN_IO_MALFORMED，内容通道未交出",
                    kFieldName[f]);
        }

        /* ⑬-c 等价性路径（`SameMove` 的枚举比较）：**合法但不同**的 kind ⇒
         *   逐字段不等，首个不等字段 = `XN_CLFIELD_KIND`（**定位单位不变**）。
         *   ★ W245：改前这里喂的是**越界** kind（99）⇒ 改后**记录读端先拒**
         *   （M4）⇒ 等价性路径**不再**把越界块判成「可解析」⇒ 本断言改喂
         *   **合法但不同**的 kind（`XN_MOVE_ARC`）⇒ `SameMove` 的比较逻辑仍被
         *   覆盖，且 `diff.left` / `diff.right` 里**不再**带越界枚举对象 ⇒ 改前
         *   那句「不得直接读 `diff.left.kind`」的告警随之作废。 */
        {
            uint8_t bad[kBufMax];
            XN_REQUIRE_TRUE(binRes.bytes <= kBufMax);
            memcpy(bad, binRes.data, static_cast<size_t>(binRes.bytes));
            PutLe32(bad + kRecOff, static_cast<uint32_t>(XN_MOVE_ARC)); // **合法**但不同
            XnClBlob a;
            memset(&a, 0, sizeof(a));
            a.structSize = static_cast<int32_t>(sizeof(XnClBlob));
            a.data = binRes.data;
            a.bytes = binRes.bytes;
            XnClBlob b = a;
            b.data = bad;
            XnClDiff diff;
            memset(&diff, 0, sizeof(diff));
            diff.structSize = static_cast<int32_t>(sizeof(XnClDiff));
            XN_CHECK_STATUS(XnCl_Equivalent(&a, &b, &binOpts, &diff));
            XN_CHECK_EQ(diff.equal, 0);
            XN_CHECK_EQ(diff.moveIndex, 0);
            XN_CHECK_EQ(diff.field, XN_CLFIELD_KIND);
        }

        /* ⑬-d ★ **W245（M4）：枚举字段越界的外部字节 ⇒ 在**导入边界**被拒**。
         *
         *   ★ **判别力**（本波的核心要求）：改前 `ReadBinaryRecord` 把外部字节
         *     **直接**转成枚举（无值域校验）⇒ 而**等价性路径从不调**
         *     `ValidateMove` ⇒ 改前**越界块被判成「可解析」**（拿自己去比自己的
         *     时候甚至判 `equal = 1`）⇒ 下面两条断言（要求 `XN_IO_MALFORMED`）
         *     在改前**必红**（实测读数见 `build/wave/w245/`）。
         *
         *   ⑬-d-1 **导入路径**：越界字节 ⇒ `XN_IO_MALFORMED` ＋ 内容通道未交出。
         *     ★ 与改前**逐位一致**（错误码 / `fault` / `moveIndex` / `offset`
         *     全部不变）⇒ 改前改后**对外行为一字未动**（D-102 ①）。
         *   ⑬-d-2 **等价性路径**：越界块**不可解析** ⇒ `XN_IO_MALFORMED`
         *     （冻结头 `XnCl_Equivalent` 的 `@retval XN_IO_MALFORMED 数据不可解析`
         *     口径；改前该口径**未被兑现**）。 */
        {
            uint8_t bad[kBufMax];
            XN_REQUIRE_TRUE(binRes.bytes <= kBufMax);
            memcpy(bad, binRes.data, static_cast<size_t>(binRes.bytes));
            PutLe32(bad + kRecOff, 99u);      // **改字节**（不写 `= 99`）

            /* ⑬-d-1 导入路径。 */
            XnClResult res;
            memset(&res, 0, sizeof(res));
            res.structSize = static_cast<int32_t>(sizeof(XnClResult));
            const int32_t kSent = 0x5A5A5A5A;
            res.nMoves = kSent;              // 哨兵（入口会清零内容通道）
            res.bytes = kSent;
            XN_CHECK_STATUS_EQ(XnCl_Import(bad, binRes.bytes, &binOpts, arena, &res),
                               XN_IO_MALFORMED);
            XN_CHECK_EQ(res.fault, XN_IOFAULT_MALFORMED);
            XN_CHECK_EQ(res.moveIndex, 0);
            XN_CHECK_EQ(res.offset, kRecOff);
            XN_CHECK_EQ(res.nMoves, 0);       // 内容通道被清零 ⇒ 未交出刀路
            XN_CHECK_EQ(res.bytes, 0);
            XN_CHECK_TRUE(res.toolpath == nullptr);
            XN_CHECK_TRUE(res.data == nullptr);
            XN_CHECK_TRUE(res.text == nullptr);

            /* ⑬-d-2 等价性路径：越界块**不可解析**（自比亦然）。 */
            XnClBlob good;
            memset(&good, 0, sizeof(good));
            good.structSize = static_cast<int32_t>(sizeof(XnClBlob));
            good.data = binRes.data;
            good.bytes = binRes.bytes;
            XnClBlob corrupt = good;
            corrupt.data = bad;
            XnClDiff dSelf;
            memset(&dSelf, 0, sizeof(dSelf));
            dSelf.structSize = static_cast<int32_t>(sizeof(XnClDiff));
            XN_CHECK_STATUS_EQ(XnCl_Equivalent(&corrupt, &corrupt, &binOpts, &dSelf),
                               XN_IO_MALFORMED);
            XN_CHECK_EQ(dSelf.equal, 0);
            XN_CHECK_EQ(dSelf.moveIndex, 0);
            XnClDiff dMix;
            memset(&dMix, 0, sizeof(dMix));
            dMix.structSize = static_cast<int32_t>(sizeof(XnClDiff));
            XN_CHECK_STATUS_EQ(XnCl_Equivalent(&corrupt, &good, &binOpts, &dMix),
                               XN_IO_MALFORMED);
            XN_CHECK_EQ(dMix.equal, 0);
        }
    }

    /* ── ⑭ W109（D-149）：文本 CL 的 `link` 新增 `STATION`（换面标记贯通）────────
     *   背景：`XnLinkKind.XN_LINK_STATION = 5` 已由 W105 冻结进 `Toolpath.h`
     *   （**既有值 0..4 一个未动**）⇒ 文本 CL 的**名字表**与 `ValidateMove` 的
     *   **`link` 值域白名单**必须**同时**认识它，否则带工位标记的 Move **导不进来**
     *   （文本读端按**名字**查值 ⇒ 查不到 ⇒ 报畸形）。
     *
     *   ⑭-1 **既有 5 个值逐字节不变**：名字表**末尾追加** ⇒ 既有名字的**下标一个
     *        未移位** ⇒ 既有名字写出的字节**逐字节不变**。判据用**手写黄金**
     *        （按 `CL.h:82-85` 的字段顺序与 `%.17g` 规则**逐字节手写**，**不依赖**
     *        被测代码的编码器 ⇒ 不自证）。
     *   ⑭-2 **旧文件兼容**：那份**手写黄金**就是一份"既有 CL 文件"（**不含**
     *        `STATION`）⇒ 导入成功 ⇒ 再导出 ⇒ 与**手写原文逐字节相同**。
     *   ⑭-3 **往返**：写出一条 `link = XN_LINK_STATION` 的 Move ⇒ 文本里确实出现
     *        `link=STATION` ⇒ 读回后 `link` **逐位**相等；既有 5 个值同样逐位相等。
     *   ⑭-4 **值域外仍被拒**：`link` = 6 / 99 ⇒ 报 `XN_IO_MALFORMED`（**错误码与
     *        既有路径一致**）+ 内容通道未交出 ⇒ 追加 `STATION` **没有**把白名单放宽。
     *   ⑭-5 **二进制 CL 往返**：link 以 **u32 原始值**承载 ⇒ 该路径**不需改实现**
     *        ⇒ 带 `XN_LINK_STATION` 的 Move 走二进制往返后 `link` **逐位**相等。 */
    {
        /* 六条 Move：link 依次取既有 5 个值 + 新增的 `STATION`。 */
        const XnLinkKind kLinks[6] = { XN_LINK_NONE, XN_LINK_CUT, XN_LINK_RETRACT,
                                      XN_LINK_SUB_BEGIN, XN_LINK_SUB_END, XN_LINK_STATION };
        const char* const kLinkNames[6] = { "NONE", "CUT", "RETRACT",
                                            "SUB_BEGIN", "SUB_END", "STATION" };
        /* 两条**既有** link 值（NONE / SUB_END）⇒ 黄金字节的比对对象。 */
        const XnLinkKind kLegacy[2] = { XN_LINK_NONE, XN_LINK_SUB_END };

        XnToolpath* legacy = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &legacy));
        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
        /* 两条**既有** link 值（NONE / SUB_END）⇒ 黄金字节的比对对象。 */
        for (int32_t i = 0; i < 2; ++i) {
            XnMove mv;
            memset(&mv, 0, sizeof(mv));
            mv.structSize = static_cast<int32_t>(sizeof(XnMove));
            mv.kind = XN_MOVE_FEED;
            mv.tool = 1;
            mv.pt = XnVec3{static_cast<double>(i), 0.0, 10.0};
            mv.axis = XnVec3{0.0, 0.0, 1.0};
            mv.feed = 100.0;
            mv.speedMode = XN_SPEED_RPM;
            mv.rpm = 3000.0;
            mv.comp = XN_COMP_OFF;
            mv.link = kLegacy[i];
            XN_CHECK_STATUS(XnToolpath_Push(legacy, &mv));
        }
        /* 六条：link 依次取既有 5 个值 + 新增的 `STATION`（**按值域顺序**）。 */
        for (int32_t i = 0; i < 6; ++i) {
            XnMove mv;
            memset(&mv, 0, sizeof(mv));
            mv.structSize = static_cast<int32_t>(sizeof(XnMove));
            mv.kind = XN_MOVE_FEED;
            mv.tool = 1;
            mv.pt = XnVec3{static_cast<double>(i), 0.0, 10.0};
            mv.axis = XnVec3{0.0, 0.0, 1.0};
            mv.feed = 100.0;
            mv.speedMode = XN_SPEED_RPM;
            mv.rpm = 3000.0;
            mv.comp = XN_COMP_OFF;
            mv.link = kLinks[i];
            XN_CHECK_STATUS(XnToolpath_Push(tp, &mv));
        }
        XN_CHECK_EQ(XnToolpath_Count(legacy), 2);
        XN_CHECK_EQ(XnToolpath_Count(tp), 6);

        XnClOpts txtOpts;
        memset(&txtOpts, 0, sizeof(txtOpts));
        txtOpts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
        txtOpts.form = XN_CL_FORM_TEXT;

        /* ⑭-1 黄金（**手写**：按 `CL.h:82-85` 的**键序**与 `%.17g` 规则逐字节写；
         *   **不含** `STATION` ⇒ 它同时就是一份"既有 CL 文件"）。 */
        static const char kLegacyText[] =
            "%XN-CL 1.0\n"
            "%FORM TEXT\n"
            "%UNIT MM\n"
            "%MOVE 2\n"
            "M kind=FEED tool=1 pt=(0,0,10) axis=(0,0,1) feed=100 spd=RPM rpm=3000 rpmMax=0 "
            "arc=NONE sense=CCW full=0 center=(0,0,0) radius=0 comp=OFF link=NONE jv=0 "
            "a=0 b=0 c=0\n"
            "M kind=FEED tool=1 pt=(1,0,10) axis=(0,0,1) feed=100 spd=RPM rpm=3000 rpmMax=0 "
            "arc=NONE sense=CCW full=0 center=(0,0,0) radius=0 comp=OFF link=SUB_END jv=0 "
            "a=0 b=0 c=0\n"
            "%END 2\n";
        const int64_t kLegacyBytes = static_cast<int64_t>(sizeof(kLegacyText) - 1);

        /* ⑭-1 导出文本 **逐字节等于**黄金 ⇒ 既有名字写出的字节一个未变。 */
        XnClResult legOut;
        memset(&legOut, 0, sizeof(legOut));
        legOut.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(legacy, &txtOpts, arena, &legOut));
        XN_CHECK_EQ(legOut.nMoves, 2);
        XN_REQUIRE_TRUE(legOut.text != nullptr);
        XN_REQUIRE_TRUE(legOut.bytes == kLegacyBytes);
        XN_CHECK_TRUE(memcmp(legOut.text, kLegacyText, static_cast<size_t>(kLegacyBytes)) == 0);
        /* （供 W109 的**跨版本字节比对**取证：同一段文本在改动前/后应逐字节相同） */
        XN_NOTE("W109 legacy CL text >>>%s<<<", legOut.text);

        /* ⑭-2 旧文件兼容：导入**手写黄金**（一份既有 CL 文件）⇒ 再导出逐字节相同。 */
        XnClResult legIn;
        memset(&legIn, 0, sizeof(legIn));
        legIn.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Import(reinterpret_cast<const uint8_t*>(kLegacyText), kLegacyBytes,
                                    &txtOpts, arena, &legIn));
        XN_CHECK_EQ(legIn.nMoves, 2);
        XN_REQUIRE_TRUE(legIn.toolpath != nullptr);
        for (int32_t i = 0; i < 2; ++i) {
            const XnMove* mv = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(legIn.toolpath, i, &mv));
            XN_REQUIRE_TRUE(mv != nullptr);
            XN_CHECK_EQ(static_cast<int32_t>(mv->link), static_cast<int32_t>(kLegacy[i]));
        }
        XnClResult legOut2;
        memset(&legOut2, 0, sizeof(legOut2));
        legOut2.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(legIn.toolpath, &txtOpts, arena, &legOut2));
        XN_REQUIRE_TRUE(legOut2.text != nullptr);
        XN_CHECK_EQ(legOut2.bytes, kLegacyBytes);
        XN_CHECK_TRUE(memcmp(legOut2.text, kLegacyText, static_cast<size_t>(kLegacyBytes)) == 0);

        /* ⑭-3 往返：`STATION` 进得去、读得回（**逐位**相等）；既有 5 个值同样。 */
        XnClResult txt;
        memset(&txt, 0, sizeof(txt));
        txt.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(tp, &txtOpts, arena, &txt));
        XN_CHECK_EQ(txt.nMoves, 6);
        XN_REQUIRE_TRUE(txt.text != nullptr);
        XN_REQUIRE_TRUE(txt.bytes > 0);
        /* 文本里确实出现 `link=STATION`（后随一个空格 ⇒ 字段名而非值的一部分）。 */
        XN_REQUIRE_TRUE(strstr(txt.text, " link=STATION ") != nullptr);
        /* 名字按序出现 ⇒ **下标未移位**（既有名字的字节位置不变）。 */
        {
            const char* p = txt.text;
            for (int32_t i = 0; i < 6; ++i) {
                const char* hit = strstr(p, " link=");
                XN_REQUIRE_TRUE(hit != nullptr);
                hit += 6;                                  // 跳过 " link="
                const char* hitEnd = strchr(hit, ' ');
                XN_REQUIRE_TRUE(hitEnd != nullptr);
                const size_t len = static_cast<size_t>(hitEnd - hit);
                XN_CHECK_EQ(len, strlen(kLinkNames[i]));
                XN_CHECK_TRUE(memcmp(hit, kLinkNames[i], len) == 0);
                p = hitEnd;
            }
            XN_CHECK_TRUE(strstr(p, " link=") == nullptr);   // 恰好 6 条
        }
        XnClResult back;
        memset(&back, 0, sizeof(back));
        back.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Import(reinterpret_cast<const uint8_t*>(txt.text), txt.bytes,
                                    &txtOpts, arena, &back));
        XN_CHECK_EQ(back.nMoves, 6);
        XN_REQUIRE_TRUE(back.toolpath != nullptr);
        for (int32_t i = 0; i < 6; ++i) {
            const XnMove* mv = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(back.toolpath, i, &mv));
            XN_REQUIRE_TRUE(mv != nullptr);
            XN_CHECK_EQ(static_cast<int32_t>(mv->link), static_cast<int32_t>(kLinks[i]));
        }

        /* ⑭-4 值域外仍被拒：`link` = 6 / 99 ⇒ 同一错误码、同一失败路径。
         *   ⚠️ **改字节**（不写 `= 6`：把越界的整数转成枚举本身就是第二处 UB）——
         *   这与 ⑬-b 的手法一致：走**二进制形态**（记录定长 ⇒ 偏移可算）。 */
        XnClOpts binOpts = txtOpts;
        binOpts.form = XN_CL_FORM_BINARY;
        XnClResult binOut;
        memset(&binOut, 0, sizeof(binOut));
        binOut.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(tp, &binOpts, arena, &binOut));
        XN_CHECK_EQ(binOut.nMoves, 6);
        XN_REQUIRE_TRUE(binOut.data != nullptr);
        {
            /* 头部 16 字节；记录内 link 的字节偏移 = 24（`CL.h:123`）。 */
            const int32_t kRecOff = 16;
            const int32_t kLinkOff = 24;
            const uint32_t kOob[2] = { 6u, 99u };
            const int32_t kBufMax = 2048;
            for (int32_t o = 0; o < 2; ++o) {
                uint8_t bad[kBufMax];
                XN_REQUIRE_TRUE(binOut.bytes <= kBufMax);
                memcpy(bad, binOut.data, static_cast<size_t>(binOut.bytes));
                PutLe32(bad + kRecOff + kLinkOff, kOob[o]);   // **改字节**
                XnClResult res;
                memset(&res, 0, sizeof(res));
                res.structSize = static_cast<int32_t>(sizeof(XnClResult));
                res.nMoves = 0x5A5A5A5A;      // 哨兵（入口会清零内容通道）
                res.bytes = 0x5A5A5A5A;
                XN_CHECK_STATUS_EQ(XnCl_Import(bad, binOut.bytes, &binOpts, arena, &res),
                                   XN_IO_MALFORMED);
                XN_CHECK_EQ(res.fault, XN_IOFAULT_MALFORMED);
                XN_CHECK_EQ(res.moveIndex, 0);
                XN_CHECK_EQ(res.offset, kRecOff);
                XN_CHECK_EQ(res.nMoves, 0);       // 内容通道被清零 ⇒ 未交出刀路
                XN_CHECK_EQ(res.bytes, 0);
                XN_CHECK_TRUE(res.toolpath == nullptr);
                XN_CHECK_TRUE(res.data == nullptr);
                XN_CHECK_TRUE(res.text == nullptr);
                XN_NOTE("W109 link=%u ⇒ XN_IO_MALFORMED（值域外仍被拒）", kOob[o]);
            }
        }

        /* ⑭-5 二进制 CL 往返（该路径**不需改实现**：link 以 u32 原始值承载）。 */
        XnClResult binIn;
        memset(&binIn, 0, sizeof(binIn));
        binIn.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Import(binOut.data, binOut.bytes, &binOpts, arena, &binIn));
        XN_CHECK_EQ(binIn.nMoves, 6);
        XN_REQUIRE_TRUE(binIn.toolpath != nullptr);
        for (int32_t i = 0; i < 6; ++i) {
            const XnMove* mv = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(binIn.toolpath, i, &mv));
            XN_REQUIRE_TRUE(mv != nullptr);
            XN_CHECK_EQ(static_cast<int32_t>(mv->link), static_cast<int32_t>(kLinks[i]));
        }
    }

    /* ── ⑮ W232：重复 id 校验的**下标语义逐位不变**（性能债 N-05 的主修法）──
     *   重复 id 校验由 O(n²) 双层扫描改成 O(n) 单遍扫描 ⇒ **报出的重复下标是宿主
     *   可见的诊断内容**（`diag.index` / `diag.objectId` / 消息文本）⇒ 必须**逐位
     *   不变**：同一个重复项、扫描顺序保持原序、**仍报最早的那个**（= 该重复 id 的
     *   **首次**出现下标，**不是**第二次出现的下标）。
     *   ⚠️ **判别力**：若实现改成"报后一次出现"或"报最后一条"，本段的 `diag.index`
     *   断言**必红**（退化输入 ② 的 ids = {1,2,3,2} ⇒ 必须报 1，不是 2/3）。 */
    {
        /* 退化输入 ①：ids = {5, 7, 7, 5}（两个重复键）⇒ 最早的重复在**下标 0**。
         *   退化输入 ②：ids = {1, 2, 3, 2}（唯一的重复键）⇒ **首次**出现在下标 1
         *   ⇒ 必须报 **1**（报 2 或 3 都是错的）。 */
        const int64_t kIds[2][4] = {
            { 5, 7, 7, 5 },
            { 1, 2, 3, 2 },
        };
        const int32_t kWantIndex[2] = { 0, 1 };
        for (int32_t c = 0; c < 2; ++c) {
            XnProjectOperation ops[4];
            memset(ops, 0, sizeof(ops));
            for (int32_t i = 0; i < 4; ++i) {
                ops[i].structSize = static_cast<int32_t>(sizeof(XnProjectOperation));
                ops[i].id = kIds[c][i];
                ops[i].groupId = -1;                 // 无引用（-1 = 无，合法）
                ops[i].toolId = -1;
                ops[i].number = i + 1;
                ops[i].seq = i;
                ops[i].enabled = 1;
                ops[i].simulated = 0;
                ops[i].stockAllow = 0.0;
                ops[i].strategyVersion = 1;
                ops[i].strategy = "zlevel";
                ops[i].comment = nullptr;
                ops[i].nParams = 0;
                ops[i].params = nullptr;
            }
            XnProject p;
            memset(&p, 0, sizeof(p));
            p.structSize = static_cast<int32_t>(sizeof(XnProject));
            p.meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
            p.meta.versionMajor = 1;
            p.meta.versionMinor = 0;
            p.meta.unit = XN_UNIT_MM;
            p.meta.feedUnit = XN_UNIT_MM_MIN;
            p.meta.strategyVersion = 1;
            p.nOperations = 4;
            p.operations = ops;

            XnProjectDiag d1;
            memset(&d1, 0, sizeof(d1));
            d1.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
            XN_CHECK_STATUS_EQ(XnProject_Validate(&p, nullptr, &d1), XN_IO_MALFORMED);
            XN_CHECK_EQ(d1.fault, XN_IOFAULT_MALFORMED);
            XN_CHECK_EQ(d1.index, kWantIndex[c]);        // ★ 报出的重复下标（逐位）
            XN_CHECK_EQ(d1.objectId, kIds[c][kWantIndex[c]]);
            XN_REQUIRE_TRUE(d1.message != nullptr);
            XN_CHECK_TRUE(strstr(d1.message, "工序 id 重复") != nullptr);

            /* 确定性（P6）：同一输入两次跑 ⇒ 诊断**逐位相同**。 */
            XnProjectDiag d2;
            memset(&d2, 0, sizeof(d2));
            d2.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
            XN_CHECK_STATUS_EQ(XnProject_Validate(&p, nullptr, &d2), XN_IO_MALFORMED);
            XN_CHECK_TRUE(memcmp(&d1, &d2, sizeof(d1)) == 0);

            /* 失败路径：写端**不改写调用方出参**、**不分配调用方的 Arena**
             *   （重复扫描的暂存表自带**私有** Arena ⇒ 调用方的 Arena 逐字节不变）。 */
            XnBytes b;
            memset(&b, 0x5A, sizeof(b));
            b.structSize = static_cast<int32_t>(sizeof(XnBytes));
            b.bytes = 777;                              // 哨兵
            const XnBytes bBefore = b;
            const int64_t arenaBefore = XnArena_Bytes(arena);
            XN_CHECK_STATUS_EQ(XnProject_Write(&p, nullptr, arena, &b), XN_IO_MALFORMED);
            XN_CHECK_TRUE(memcmp(&b, &bBefore, sizeof(b)) == 0);
            XN_CHECK_EQ(XnArena_Bytes(arena), arenaBefore);
        }

        /* 退化输入 ③：刀路的 `operationId` = {10, 20, 10, 20} ⇒ 必须报**下标 0**；
         *   ④ = {30, 40, 40, 50} ⇒ 唯一的重复键**首次**出现在下标 1 ⇒ 必须报 **1**。 */
        {
            const int64_t kPathIds[2][4] = {
                { 10, 20, 10, 20 },
                { 30, 40, 40, 50 },
            };
            const int32_t kPathWant[2] = { 0, 1 };
            for (int32_t c = 0; c < 2; ++c) {
                XnProjectOperation ops[2];
                memset(ops, 0, sizeof(ops));
                for (int32_t i = 0; i < 2; ++i) {
                    ops[i].structSize = static_cast<int32_t>(sizeof(XnProjectOperation));
                    ops[i].id = 100 + i;              // 工序 id 互不相同（不触发工序族重复）
                    ops[i].groupId = -1;
                    ops[i].toolId = -1;
                    ops[i].number = i + 1;
                    ops[i].seq = i;
                    ops[i].enabled = 1;
                    ops[i].simulated = 0;
                    ops[i].stockAllow = 0.0;
                    ops[i].strategyVersion = 1;
                    ops[i].strategy = "zlevel";
                    ops[i].comment = nullptr;
                    ops[i].nParams = 0;
                    ops[i].params = nullptr;
                }
                XnProjectPath paths[4];
                memset(paths, 0, sizeof(paths));
                for (int32_t i = 0; i < 4; ++i) {
                    paths[i].structSize = static_cast<int32_t>(sizeof(XnProjectPath));
                    paths[i].operationId = kPathIds[c][i];
                    paths[i].nMoves = 0;
                    paths[i].cl = nullptr;
                    paths[i].bytes = 0;
                    paths[i].crc = 0;
                }
                XnProject p;
                memset(&p, 0, sizeof(p));
                p.structSize = static_cast<int32_t>(sizeof(XnProject));
                p.meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
                p.meta.versionMajor = 1;
                p.meta.versionMinor = 0;
                p.meta.unit = XN_UNIT_MM;
                p.meta.feedUnit = XN_UNIT_MM_MIN;
                p.meta.strategyVersion = 1;
                p.nOperations = 2;
                p.operations = ops;
                p.nPaths = 4;
                p.paths = paths;

                XnProjectDiag d;
                memset(&d, 0, sizeof(d));
                d.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
                XN_CHECK_STATUS_EQ(XnProject_Validate(&p, nullptr, &d), XN_IO_MALFORMED);
                XN_CHECK_EQ(d.fault, XN_IOFAULT_MALFORMED);
                XN_CHECK_EQ(d.index, kPathWant[c]);       // ★ 报出的重复下标（逐位）
                XN_CHECK_EQ(d.objectId, kPathIds[c][kPathWant[c]]);
                XN_REQUIRE_TRUE(d.message != nullptr);
                XN_CHECK_TRUE(strstr(d.message, "工序刀路重复") != nullptr);
            }
        }
        XN_NOTE("W232 实测：重复 id / 重复刀路的**报出下标逐位不变**（仍报最早的那个），"
                "失败路径调用方出参未改写、调用方 Arena 未分配");
    }

    /* ── ⑯ W235：引用闭合检查的**诊断逐位不变**（性能债 N-05 的残余二次项）──
     *   引用闭合检查由"**每条 X 线性扫整张 Y**"（二次）改成"**一次建索引、
     *   多处复用**"（线性）⇒ 判定结果必须**逐位相同**：报出的**下标 / 对象 id /
     *   消息文本 / 错误码**一字不变；且**多个错误并存时先报哪一个**也不变
     *   （**检查顺序一字未动**）。
     *   ⚠️ **判别力**：若实现把索引的"命中"判反（空槽当成命中 ⇒ 悬空引用被判成
     *   "存在"），⑯-1 / ⑯-2 的断言**必红**。 */
    {
        /* ⑯-1 九处**引用闭合检查点**：每处注入一个悬空引用 ⇒ 诊断**逐位**钉住。 */
        {   /* S1：装夹引用的机床不存在 */
            XnRefBase b;
            FillRefBase(&b);
            b.setup.machineId = 999;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 31);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "装夹引用的机床不存在") == 0);
        }
        {   /* S2：装夹引用的零件资源不存在 */
            XnRefBase b;
            FillRefBase(&b);
            b.setup.partId = 998;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 31);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "装夹引用的零件资源不存在") == 0);
        }
        {   /* S3：装夹引用的毛坯资源不存在 */
            XnRefBase b;
            FillRefBase(&b);
            b.setup.stockSolidId = 997;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 31);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "装夹引用的毛坯资源不存在") == 0);
        }
        {   /* S4：装夹引用的夹具资源不存在 */
            XnRefBase b;
            FillRefBase(&b);
            b.setup.fixtureSolidId = 996;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 31);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "装夹引用的夹具资源不存在") == 0);
        }
        {   /* S5：工序组引用的装夹不存在 */
            XnRefBase b;
            FillRefBase(&b);
            b.group.setupId = 995;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 41);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "工序组引用的装夹不存在") == 0);
        }
        {   /* S6：工序组引用的几何资源不存在 */
            XnRefBase b;
            FillRefBase(&b);
            b.group.geomSetId = 994;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 41);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "工序组引用的几何资源不存在") == 0);
        }
        {   /* S7：工序引用的工序组不存在（工序 0） */
            XnRefBase b;
            FillRefBase(&b);
            b.ops[0].groupId = 993;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 101);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "工序引用的工序组不存在") == 0);
        }
        {   /* S8：工序引用的刀具不存在（工序 1 ⇒ 下标 **1**） */
            XnRefBase b;
            FillRefBase(&b);
            b.ops[1].toolId = 992;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 102);
            XN_CHECK_EQ(s.index, 1);
            XN_CHECK_TRUE(strcmp(s.message, "工序引用的刀具不存在") == 0);
        }
        {   /* S9：刀路引用的工序不存在（刀路 1 ⇒ 下标 **1**） */
            XnRefBase b;
            FillRefBase(&b);
            b.paths[1].operationId = 991;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 991);
            XN_CHECK_EQ(s.index, 1);
            XN_CHECK_TRUE(strcmp(s.message, "刀路引用的工序不存在") == 0);
        }

        /* ⑯-2 **定序**：多个错误并存时**先报哪一个**必须逐位不变
         *     （⇒ **检查顺序一字未动**：索引化不得重排任何一段检查）。 */
        {   /* O1：工序 id 重复（⑦ 的族内重复检查）**先于**刀路悬空引用（⑧） */
            XnRefBase b;
            FillRefBase(&b);
            b.ops[1].id = 101;                 // 与工序 0 重复
            b.paths[1].operationId = 991;      // 刀路 1 的悬空引用
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 101);
            XN_CHECK_EQ(s.index, 0);           // ★ 重复下标（仍是**最早**的那个）
            XN_CHECK_TRUE(strcmp(s.message, "工序 id 重复") == 0);
        }
        {   /* O2：工序 0 的参数类型非法 **先于** 工序 1 的工序组悬空引用
             *     （二者同在 ⑦ 的**同一条循环**里 ⇒ 顺序按工序下标） */
            XnProjectParam prm[1];
            memset(prm, 0, sizeof(prm));
            prm[0].structSize = static_cast<int32_t>(sizeof(XnProjectParam));
            prm[0].type = 999;                            // 值域外（`type` 是 int32_t）
            prm[0].key = "zlevel_stepdown";
            prm[0].num = 2.0;
            XnRefBase b;
            FillRefBase(&b);
            b.ops[0].nParams = 1;
            b.ops[0].params = prm;
            b.ops[1].groupId = 993;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 101);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "工序参数类型非法") == 0);
        }
        {   /* O3：装夹悬空机床（⑤）**先于** 工序组悬空装夹（⑥） */
            XnRefBase b;
            FillRefBase(&b);
            b.setup.machineId = 999;
            b.group.setupId = 995;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 31);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "装夹引用的机床不存在") == 0);
        }
        {   /* O4：工序组悬空几何资源（⑥）**先于** 工序悬空工序组（⑦） */
            XnRefBase b;
            FillRefBase(&b);
            b.group.geomSetId = 994;
            b.ops[0].groupId = 993;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 41);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "工序组引用的几何资源不存在") == 0);
        }
        {   /* O5：工序悬空工序组（⑦）**先于** 刀路悬空工序（⑧） */
            XnRefBase b;
            FillRefBase(&b);
            b.ops[0].groupId = 993;
            b.paths[1].operationId = 991;
            const XnDiagSnapshot s = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_STATUS_EQ(s.status, XN_IO_MALFORMED);
            XN_CHECK_EQ(s.fault, static_cast<int32_t>(XN_IOFAULT_MALFORMED));
            XN_CHECK_EQ(s.objectId, 101);
            XN_CHECK_EQ(s.index, 0);
            XN_CHECK_TRUE(strcmp(s.message, "工序引用的工序组不存在") == 0);
        }

        /* ⑯-3 **确定性（P6）**：同一输入两次跑 ⇒ 诊断**逐位相同**。 */
        {
            XnRefBase b;
            FillRefBase(&b);
            b.paths[1].operationId = 991;
            const XnDiagSnapshot s1 = SnapshotValidate(&b.proj, nullptr);
            const XnDiagSnapshot s2 = SnapshotValidate(&b.proj, nullptr);
            XN_CHECK_TRUE(memcmp(&s1, &s2, sizeof(s1)) == 0);
        }

        /* ⑯-4 **失败路径**：写端**不改写调用方出参**、**不分配调用方的 Arena**
         *   （引用闭合的索引自带**私有** Arena ⇒ 调用方的 Arena 逐字节不变）。 */
        {
            XnRefBase b;
            FillRefBase(&b);
            b.paths[1].operationId = 991;
            XnBytes out;
            memset(&out, 0x5A, sizeof(out));
            out.structSize = static_cast<int32_t>(sizeof(XnBytes));
            out.bytes = 777;                              // 哨兵
            const XnBytes before = out;
            const int64_t arenaBefore = XnArena_Bytes(arena);
            XN_CHECK_STATUS_EQ(XnProject_Write(&b.proj, nullptr, arena, &out), XN_IO_MALFORMED);
            XN_CHECK_TRUE(memcmp(&out, &before, sizeof(out)) == 0);
            XN_CHECK_EQ(XnArena_Bytes(arena), arenaBefore);
        }

        /* ⑯-5 **工程文件逐字节不变**：写出的字节数 + FNV-1a 64 哈希**钉住改前的值**
         *   （常量取自**改前**实现 ⇒ 任何字节变化必红）。 */
        {
            XnRefBase b;
            FillRefBase(&b);
            XnFormatLimits lim;
            memset(&lim, 0, sizeof(lim));
            lim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
            XnBytes bytes;
            memset(&bytes, 0, sizeof(bytes));
            bytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
            XN_CHECK_STATUS(XnProject_Write(&b.proj, &lim, arena, &bytes));
            XN_CHECK_EQ(bytes.bytes, kRefFileBytes);
            const uint64_t h = Fnv1a64(bytes.data, bytes.bytes);
            XN_CHECK_EQ(static_cast<long long>(static_cast<uint32_t>(h & 0xFFFFFFFFULL)),
                        kRefFileHashLo);
            XN_CHECK_EQ(static_cast<long long>(static_cast<uint32_t>(h >> 32)), kRefFileHashHi);
        }
        XN_NOTE("W235 实测：九处引用闭合检查点与五组定序用例的**诊断逐位不变**，"
                "失败路径调用方出参未改写、调用方 Arena 未分配，工程文件逐字节不变");
    }

    /* ── ⑰ W253：等价性路径补上记录级校验（「after」次序＝先比对、后校验）──────
     *   缺陷：`EquivalentBinary` / `EquivalentText` **从不调** `ValidateMove` ⇒ 冻结头
     *   `XnCl_Equivalent` 的 `@retval XN_IO_MALFORMED 数据不可解析` 在等价性路径上
     *   **未被兑现**（W245 之后：二进制路径只剩**枚举域 6 条**被记录读端兜住 ⇒ 仍有
     *   **13/19** 条记录级判据**无人把守**；文本路径的读端已兜住 **17/19** 条 ⇒ 只剩
     *   **2** 条：「刀轴非单位」与「圆弧 `radius <= 0`」）。
     *   处置（负责人裁定）：**「after」次序**＝**先逐字段比对、后校验记录级不变量**
     *   ——两条记录**逐字段相等** ⇒ 再校验 ⇒ 不满足 ⇒ `XN_IO_MALFORMED` ＋
     *   `out->field`（**真值**＝首个违规字段）＋ `out->moveIndex`。
     *   ⚠️ **刻意口径**（**不是漏判**）：两块**不等**时**照旧**报「不等价」（`XN_OK` ＋
     *   `equal = 0` ＋ `field` = 首个不等字段）——等价性路径的职责是**逐字段比对**，
     *   「坏 vs 好」的**差异信息**比「谁坏」更有用 ⇒ **不等时不报 MALFORMED**。
     *   ⚠️ **判别力**：本段全部断言**只**依赖「等价性路径的记录级校验」⇒ 把该校验
     *   删掉（**只回退实现、保留测试**）⇒ 下面每一条 MALFORMED 断言**必红**。 */
    {
        /* 二进制形态的记录布局（**定长** ⇒ 偏移可算）：头 16 字节；记录 168 字节
         *   ＝ u[0..8]（9×4）＋ pad（4）＋ d[0..15]（16×8）；
         *   u[0]=kind / u[1]=tool / u[2]=speedMode / u[3]=arcPlane / u[4]=arcSense /
         *   u[5]=comp / u[6]=link / u[7]=jointValid / u[8]=arcFull；
         *   d[0]=feed / d[1]=rpm / d[2]=rpmMax / d[3..5]=pt / d[6..8]=axis /
         *   d[9..11]=center / d[12]=radius / d[13..15]=a,b,c。 */
        const int32_t kHdr = 16;
        const int32_t kRec = 168;
        const int32_t kBufMax = 2048;

        /* 基线刀路 ①：一条**合法**的 FEED（刀轴为单位向量、实数全有限、标志合法）。 */
        XnToolpath* tpFeed = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpFeed));
        XnMove mv;
        memset(&mv, 0, sizeof(mv));
        mv.structSize = static_cast<int32_t>(sizeof(XnMove));
        mv.kind = XN_MOVE_FEED;
        mv.tool = 1;
        mv.pt = XnVec3{ 0.0, 0.0, 10.0 };
        mv.axis = XnVec3{ 0.0, 0.0, 1.0 };
        mv.feed = 100.0;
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
        mv.a = 0.0;
        mv.b = 0.0;
        mv.c = 0.0;
        XN_CHECK_STATUS(XnToolpath_Push(tpFeed, &mv));

        /* 基线刀路 ②：一条**合法**的 ARC（圆心 (0,0,0) / 半径 5）＋ 它前面那条 FEED
         *   的刀尖 (5,0,0) **落在圆上** ⇒ 满足 IR 写入门（D-56）的圆自洽判据。 */
        XnToolpath* tpArc = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpArc));
        XnMove mvArcPrev;
        memset(&mvArcPrev, 0, sizeof(mvArcPrev));
        mvArcPrev.structSize = static_cast<int32_t>(sizeof(XnMove));
        mvArcPrev.kind = XN_MOVE_FEED;
        mvArcPrev.tool = 1;
        mvArcPrev.pt = XnVec3{ 5.0, 0.0, 0.0 };
        mvArcPrev.axis = XnVec3{ 0.0, 0.0, 1.0 };
        mvArcPrev.feed = 100.0;
        mvArcPrev.speedMode = XN_SPEED_RPM;
        mvArcPrev.rpm = 3000.0;
        mvArcPrev.arcPlane = XN_ARC_NONE;
        mvArcPrev.arcSense = XN_ARC_CCW;
        XN_CHECK_STATUS(XnToolpath_Push(tpArc, &mvArcPrev));
        XnMove mvArc;
        memset(&mvArc, 0, sizeof(mvArc));
        mvArc.structSize = static_cast<int32_t>(sizeof(XnMove));
        mvArc.kind = XN_MOVE_ARC;
        mvArc.tool = 1;
        mvArc.pt = XnVec3{ 0.0, 5.0, 0.0 };
        mvArc.axis = XnVec3{ 0.0, 0.0, 1.0 };
        mvArc.feed = 100.0;
        mvArc.speedMode = XN_SPEED_RPM;
        mvArc.rpm = 3000.0;
        mvArc.arcPlane = XN_ARC_XY;
        mvArc.arcSense = XN_ARC_CCW;
        mvArc.center = XnVec3{ 0.0, 0.0, 0.0 };
        mvArc.radius = 5.0;
        mvArc.comp = XN_COMP_OFF;
        mvArc.link = XN_LINK_NONE;
        XN_CHECK_STATUS(XnToolpath_Push(tpArc, &mvArc));

        XnClOpts binOpts;
        memset(&binOpts, 0, sizeof(binOpts));
        binOpts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
        binOpts.form = XN_CL_FORM_BINARY;
        XnClResult feedRes;
        memset(&feedRes, 0, sizeof(feedRes));
        feedRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(tpFeed, &binOpts, arena, &feedRes));
        XN_REQUIRE_TRUE(feedRes.data != nullptr);
        XnClResult arcRes;
        memset(&arcRes, 0, sizeof(arcRes));
        arcRes.structSize = static_cast<int32_t>(sizeof(XnClResult));
        XN_CHECK_STATUS(XnCl_Export(tpArc, &binOpts, arena, &arcRes));
        XN_REQUIRE_TRUE(arcRes.data != nullptr);

        /* 合法块**自比**仍是「等价」⇒ 新增的记录级校验**不误伤**合法路径。 */
        {
            XnClBlob bl;
            memset(&bl, 0, sizeof(bl));
            bl.structSize = static_cast<int32_t>(sizeof(XnClBlob));
            bl.data = feedRes.data;
            bl.bytes = feedRes.bytes;
            XnClDiff d;
            memset(&d, 0, sizeof(d));
            d.structSize = static_cast<int32_t>(sizeof(XnClDiff));
            XN_CHECK_STATUS(XnCl_Equivalent(&bl, &bl, &binOpts, &d));
            XN_CHECK_EQ(d.equal, 1);
            XN_CHECK_EQ(d.moveIndex, -1);
            XN_CHECK_EQ(d.field, XN_CLFIELD_NONE);
        }

        /* 一条判据的**四项**断言（**自比** / **坏 vs 好** / **导入路径** / **确定性**）。 */
        auto checkOne = [&](const uint8_t* bad, int64_t badBytes,
                            const uint8_t* good, int64_t goodBytes,
                            int32_t wantField, int32_t wantIndex, const char* name) {
            XnClBlob bl;
            memset(&bl, 0, sizeof(bl));
            bl.structSize = static_cast<int32_t>(sizeof(XnClBlob));
            bl.data = bad;
            bl.bytes = badBytes;
            XnClBlob bg = bl;
            bg.data = good;
            bg.bytes = goodBytes;

            /* ① **反向对照**：两块**都坏但相同** ⇒ 逐字段相等 ⇒ 再校验 ⇒ 坏 ⇒
             *    `XN_IO_MALFORMED` ＋ `out->field` 给**真值** ＋ `out->moveIndex`。
             *    ⚠️ 与 ⑬-d-2 **不是同一情形**：⑬-d-2 改的是**枚举域**（kind = 99）
             *    ⇒ 在**记录读端**就被拒（**比对之前**）⇒ 本条改的字节**能被解析**
             *    ⇒ 拒它的是**本波新增的记录级校验** ⇒ 不是重复断言。 */
            XnClDiff dSelf;
            memset(&dSelf, 0, sizeof(dSelf));
            dSelf.structSize = static_cast<int32_t>(sizeof(XnClDiff));
            XN_CHECK_STATUS_EQ(XnCl_Equivalent(&bl, &bl, &binOpts, &dSelf), XN_IO_MALFORMED);
            XN_CHECK_EQ(dSelf.equal, 0);
            XN_CHECK_EQ(dSelf.field, wantField);
            XN_CHECK_EQ(dSelf.moveIndex, wantIndex);

            /* ② **刻意口径**：坏 vs 好 ⇒ **照旧**报「不等价」（`XN_OK` ＋ `equal = 0`
             *    ＋ `field` = 首个不等字段）⇒ 给的是**差异信息**，不是「谁坏」。 */
            XnClDiff dMix;
            memset(&dMix, 0, sizeof(dMix));
            dMix.structSize = static_cast<int32_t>(sizeof(XnClDiff));
            XN_CHECK_STATUS(XnCl_Equivalent(&bl, &bg, &binOpts, &dMix));
            XN_CHECK_EQ(dMix.equal, 0);
            XN_CHECK_EQ(dMix.field, wantField);
            XN_CHECK_EQ(dMix.moveIndex, wantIndex);

            /* ③ **导入路径逐位不变**：同一块坏数据在导入路径上**仍被拒**
             *    （导入路径本就 **19/19** 覆盖 ⇒ 本波**未**改它的校验逻辑）。 */
            XnClResult res;
            memset(&res, 0, sizeof(res));
            res.structSize = static_cast<int32_t>(sizeof(XnClResult));
            XN_CHECK_STATUS_EQ(XnCl_Import(bad, badBytes, &binOpts, arena, &res),
                               XN_IO_MALFORMED);
            XN_CHECK_EQ(res.moveIndex, wantIndex);
            XN_CHECK_EQ(res.nMoves, 0);

            /* ④ **确定性（P6）**：同一输入两次跑 ⇒ 出参**逐位相同**。 */
            XnClDiff dAgain;
            memset(&dAgain, 0, sizeof(dAgain));
            dAgain.structSize = static_cast<int32_t>(sizeof(XnClDiff));
            XN_CHECK_STATUS_EQ(XnCl_Equivalent(&bl, &bl, &binOpts, &dAgain), XN_IO_MALFORMED);
            XN_CHECK_TRUE(memcmp(&dSelf, &dAgain, sizeof(dSelf)) == 0);
            XN_NOTE("W253 二进制 %s：坏-vs-坏 ⇒ MALFORMED（field=%d, idx=%d）；"
                    "坏-vs-好 ⇒ 仍报不等价", name, static_cast<int>(wantField),
                    static_cast<int>(wantIndex));
        };

        /* ⑰-1 **二进制形态：六条判据逐一注入**（每条**只违反一条**记录级判据）。
         *   **选这六条的理由**（**代表性**，不是穷举 13 条）：
         *   ① `tool < 0`（TOOL）——**整型**类（负刀具号）；
         *   ② `jointValid ∉ {0,1}`（JOINTVALID）——**标志**类（0/1 之外的取值）；
         *   ③ `arcFull ∉ {0,1}`（ARCFULL）——**标志**类的另一条（两个标志都覆盖）；
         *   ④ `pt` 非有限（PT）——**浮点**类（NaN；引擎不变量「坐标恒有限」）；
         *   ⑤ 刀轴非单位（AXIS）——**几何不变量**类（且这条**文本路径也缺** ⇒
         *      文本侧靠它拿覆盖）；
         *   ⑥ 圆弧 `radius <= 0`（RADIUS）——**圆弧**类（且这条**文本路径也缺**）。
         *   ⇒ 六条覆盖**四个判据族**；余下 7 条（二进制缺的 13 条里的另外 7 条）
         *   与上述**同族**（8 条有限性同属浮点族、另 1 条是另一条有限性）⇒
         *   **代表性**而非穷举 ⇒ 判别力由「删掉校验 ⇒ 全红」保证。 */
        {   /* ① `tool < 0`（u32 tool = 0xFFFFFFFF ⇒ int32 −1）。 */
            uint8_t bad[kBufMax];
            XN_REQUIRE_TRUE(feedRes.bytes <= kBufMax);
            memcpy(bad, feedRes.data, static_cast<size_t>(feedRes.bytes));
            PutLe32(bad + kHdr + 4, 0xFFFFFFFFu);
            checkOne(bad, feedRes.bytes, feedRes.data, feedRes.bytes,
                     XN_CLFIELD_TOOL, 0, "tool<0");
        }
        {   /* ② `jointValid ∉ {0,1}`。 */
            uint8_t bad[kBufMax];
            XN_REQUIRE_TRUE(feedRes.bytes <= kBufMax);
            memcpy(bad, feedRes.data, static_cast<size_t>(feedRes.bytes));
            PutLe32(bad + kHdr + 28, 2u);
            checkOne(bad, feedRes.bytes, feedRes.data, feedRes.bytes,
                     XN_CLFIELD_JOINTVALID, 0, "jointValid∉{0,1}");
        }
        {   /* ③ `arcFull ∉ {0,1}`。 */
            uint8_t bad[kBufMax];
            XN_REQUIRE_TRUE(feedRes.bytes <= kBufMax);
            memcpy(bad, feedRes.data, static_cast<size_t>(feedRes.bytes));
            PutLe32(bad + kHdr + 32, 7u);
            checkOne(bad, feedRes.bytes, feedRes.data, feedRes.bytes,
                     XN_CLFIELD_ARCFULL, 0, "arcFull∉{0,1}");
        }
        {   /* ④ `pt` 非有限（NaN 位模式 ⇒ **改字节**，不写 NaN 字面量）。 */
            uint8_t bad[kBufMax];
            XN_REQUIRE_TRUE(feedRes.bytes <= kBufMax);
            memcpy(bad, feedRes.data, static_cast<size_t>(feedRes.bytes));
            PutLe64(bad + kHdr + 64, 0x7FF8000000000000ull);
            checkOne(bad, feedRes.bytes, feedRes.data, feedRes.bytes,
                     XN_CLFIELD_PT, 0, "pt 非有限");
        }
        {   /* ⑤ 刀轴非单位（axis.x = 0.5 ⇒ 长度 √1.25 ≠ 1）。 */
            uint8_t bad[kBufMax];
            XN_REQUIRE_TRUE(feedRes.bytes <= kBufMax);
            memcpy(bad, feedRes.data, static_cast<size_t>(feedRes.bytes));
            PutLeF64(bad + kHdr + 88, 0.5);
            checkOne(bad, feedRes.bytes, feedRes.data, feedRes.bytes,
                     XN_CLFIELD_AXIS, 0, "刀轴非单位");
        }
        {   /* ⑥ 圆弧 `radius <= 0`（**第 1 条**记录（ARC）的 radius 5 → 0）。 */
            uint8_t bad[kBufMax];
            XN_REQUIRE_TRUE(arcRes.bytes <= kBufMax);
            memcpy(bad, arcRes.data, static_cast<size_t>(arcRes.bytes));
            PutLeF64(bad + kHdr + kRec + 136, 0.0);
            checkOne(bad, arcRes.bytes, arcRes.data, arcRes.bytes,
                     XN_CLFIELD_RADIUS, 1, "圆弧 radius<=0");
        }

        /* ⑰-2 **文本形态**：文本读端已兜住 **17/19** 条 ⇒ 只剩**两条**没人把守 ⇒
         *   这里逐一注入（「手写」文本：按 `CL.h` 的**键序**与 `%.17g` 规则逐字节写）。 */
        {
            static const char kGoodText[] =
                "%XN-CL 1.0\n"
                "%FORM TEXT\n"
                "%UNIT MM\n"
                "%MOVE 1\n"
                "M kind=FEED tool=1 pt=(0,0,10) axis=(0,0,1) feed=100 spd=RPM rpm=3000 "
                "rpmMax=0 arc=NONE sense=CCW full=0 center=(0,0,0) radius=0 comp=OFF "
                "link=NONE jv=0 a=0 b=0 c=0\n"
                "%END 1\n";
            static const char kBadAxisText[] =          /* 刀轴非单位 */
                "%XN-CL 1.0\n"
                "%FORM TEXT\n"
                "%UNIT MM\n"
                "%MOVE 1\n"
                "M kind=FEED tool=1 pt=(0,0,10) axis=(0.5,0,1) feed=100 spd=RPM rpm=3000 "
                "rpmMax=0 arc=NONE sense=CCW full=0 center=(0,0,0) radius=0 comp=OFF "
                "link=NONE jv=0 a=0 b=0 c=0\n"
                "%END 1\n";
            static const char kGoodArcText[] =          /* kind=ARC 且 radius = 5（合法） */
                "%XN-CL 1.0\n"
                "%FORM TEXT\n"
                "%UNIT MM\n"
                "%MOVE 1\n"
                "M kind=ARC tool=1 pt=(0,0,10) axis=(0,0,1) feed=100 spd=RPM rpm=3000 "
                "rpmMax=0 arc=XY sense=CCW full=0 center=(0,0,0) radius=5 comp=OFF "
                "link=NONE jv=0 a=0 b=0 c=0\n"
                "%END 1\n";
            static const char kBadArcText[] =           /* kind=ARC 但 radius = 0 */
                "%XN-CL 1.0\n"
                "%FORM TEXT\n"
                "%UNIT MM\n"
                "%MOVE 1\n"
                "M kind=ARC tool=1 pt=(0,0,10) axis=(0,0,1) feed=100 spd=RPM rpm=3000 "
                "rpmMax=0 arc=XY sense=CCW full=0 center=(0,0,0) radius=0 comp=OFF "
                "link=NONE jv=0 a=0 b=0 c=0\n"
                "%END 1\n";

            XnClOpts txtOpts;
            memset(&txtOpts, 0, sizeof(txtOpts));
            txtOpts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
            txtOpts.form = XN_CL_FORM_TEXT;

            /* 合法文本块**自比**仍是「等价」⇒ 新校验**不误伤**合法路径。 */
            {
                XnClBlob bl;
                memset(&bl, 0, sizeof(bl));
                bl.structSize = static_cast<int32_t>(sizeof(XnClBlob));
                bl.data = reinterpret_cast<const uint8_t*>(kGoodText);
                bl.bytes = static_cast<int64_t>(strlen(kGoodText));
                XnClDiff d;
                memset(&d, 0, sizeof(d));
                d.structSize = static_cast<int32_t>(sizeof(XnClDiff));
                XN_CHECK_STATUS(XnCl_Equivalent(&bl, &bl, &txtOpts, &d));
                XN_CHECK_EQ(d.equal, 1);
                XN_CHECK_EQ(d.moveIndex, -1);
                XN_CHECK_EQ(d.field, XN_CLFIELD_NONE);
            }

            auto checkText = [&](const char* badText, const char* goodText,
                                 int32_t wantField, const char* name) {
                const int64_t badBytes = static_cast<int64_t>(strlen(badText));
                const int64_t goodBytes = static_cast<int64_t>(strlen(goodText));
                XnClBlob bl;
                memset(&bl, 0, sizeof(bl));
                bl.structSize = static_cast<int32_t>(sizeof(XnClBlob));
                bl.data = reinterpret_cast<const uint8_t*>(badText);
                bl.bytes = badBytes;
                XnClBlob bg = bl;
                bg.data = reinterpret_cast<const uint8_t*>(goodText);
                bg.bytes = goodBytes;

                /* ① **反向对照**：两块**都坏但相同** ⇒ 逐字段相等 ⇒ 再校验 ⇒ 坏。 */
                XnClDiff dSelf;
                memset(&dSelf, 0, sizeof(dSelf));
                dSelf.structSize = static_cast<int32_t>(sizeof(XnClDiff));
                XN_CHECK_STATUS_EQ(XnCl_Equivalent(&bl, &bl, &txtOpts, &dSelf),
                                   XN_IO_MALFORMED);
                XN_CHECK_EQ(dSelf.equal, 0);
                XN_CHECK_EQ(dSelf.field, wantField);
                XN_CHECK_EQ(dSelf.moveIndex, 0);

                /* ② **刻意口径**：坏 vs 好 ⇒ **照旧**报「不等价」。 */
                XnClDiff dMix;
                memset(&dMix, 0, sizeof(dMix));
                dMix.structSize = static_cast<int32_t>(sizeof(XnClDiff));
                XN_CHECK_STATUS(XnCl_Equivalent(&bl, &bg, &txtOpts, &dMix));
                XN_CHECK_EQ(dMix.equal, 0);
                XN_CHECK_EQ(dMix.field, wantField);

                /* ③ **导入路径逐位不变**：文本读端本就兜住这 17 条 ⇒ 仍被拒。 */
                XnClResult res;
                memset(&res, 0, sizeof(res));
                res.structSize = static_cast<int32_t>(sizeof(XnClResult));
                XN_CHECK_STATUS_EQ(XnCl_Import(bl.data, bl.bytes, &txtOpts, arena, &res),
                                   XN_IO_MALFORMED);
                XN_CHECK_EQ(res.moveIndex, 0);
                XN_CHECK_EQ(res.nMoves, 0);
                XN_NOTE("W253 文本 %s：坏-vs-坏 ⇒ MALFORMED（field=%d）；"
                        "坏-vs-好 ⇒ 仍报不等价", name, static_cast<int>(wantField));
            };

            checkText(kBadAxisText, kGoodText, XN_CLFIELD_AXIS, "刀轴非单位");
            checkText(kBadArcText, kGoodArcText, XN_CLFIELD_RADIUS, "圆弧 radius<=0");
        }
        XN_NOTE("W253 实测：等价性路径补上记录级校验（「after」次序）⇒ 坏-vs-坏 ⇒ "
                "XN_IO_MALFORMED 且 out->field 给真值；坏-vs-好 ⇒ 仍报「不等价」"
                "（刻意口径）；导入路径对外行为逐位不变");
    }

    XnArena_Destroy(arena);
}

// ── L12-④ 归档：写读往返 / 标记枚举两段式 / 损坏分级 / 确定性 ──────────────
XN_TEST(Unit, IoArchiveMarks)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    /* ── 造内容区（**按格式规范逐字段手写**，不依赖被测代码的编码器）─────
     *   0:u32 nMarks = 2
     *   标记表：2 × 32 字节（markId / parentMarkId / recordKind / opCount /
     *           contentBytes）
     *   u32 nOps = 0
     */
    const int32_t kMarkBytes = 32;
    const int32_t kContentBytes = 4 + 2 * kMarkBytes + 4;
    uint8_t content[kContentBytes];
    memset(content, 0, sizeof(content));
    PutLe32(content + 0, 2u);                        // nMarks
    PutLe64(content + 4, 1u);                        // mark[0].markId
    PutLe64(content + 12, static_cast<uint64_t>(-1)); // mark[0].parentMarkId = -1
    PutLe32(content + 20, static_cast<uint32_t>(XN_ARCHREC_SNAPSHOT));
    PutLe32(content + 24, 0u);                       // mark[0].opCount
    PutLe64(content + 28, 0u);                       // mark[0].contentBytes
    PutLe64(content + 4 + kMarkBytes, 2u);           // mark[1].markId
    PutLe64(content + 4 + kMarkBytes + 8, 1u);       // mark[1].parentMarkId = 1
    PutLe32(content + 4 + kMarkBytes + 16, static_cast<uint32_t>(XN_ARCHREC_DELTA));
    PutLe32(content + 4 + kMarkBytes + 20, 0u);
    PutLe64(content + 4 + kMarkBytes + 24, 0u);
    PutLe32(content + 4 + 2 * kMarkBytes, 0u);       // nOps = 0

    XnArchiveMeta meta;
    memset(&meta, 0, sizeof(meta));
    meta.structSize = static_cast<int32_t>(sizeof(XnArchiveMeta));
    meta.versionMajor = 1;
    meta.versionMinor = 0;
    meta.baseMarkId = 1;
    meta.nMarks = 2;
    meta.nOps = 0;
    meta.createdUnixMs = 1700000000000ll;            // **固定时间戳**（不取宿主时钟）

    XnArchivePayload payload;
    memset(&payload, 0, sizeof(payload));
    payload.structSize = static_cast<int32_t>(sizeof(XnArchivePayload));
    payload.data = content;
    payload.bytes = kContentBytes;

    XnBytes archive;
    memset(&archive, 0, sizeof(archive));
    archive.structSize = static_cast<int32_t>(sizeof(XnBytes));
    XN_CHECK_STATUS(XnArchive_Write(&meta, &payload, nullptr, arena, &archive));
    XN_REQUIRE_TRUE(archive.data != nullptr);
    XN_CHECK_TRUE(archive.bytes > 0);

    /* ── ① 读回：标记数、标记内容与原始一致 ───────────────────────────── */
    XnArchiveContent back;
    memset(&back, 0, sizeof(back));
    back.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
    XN_CHECK_STATUS(XnArchive_Read(archive.data, archive.bytes, nullptr, arena, &back));
    XN_CHECK_EQ(back.nMarks, 2);
    XN_REQUIRE_TRUE(back.marks != nullptr);
    XN_CHECK_EQ(back.marks[0].markId, 1);
    XN_CHECK_EQ(back.marks[0].parentMarkId, -1);
    XN_CHECK_EQ(back.marks[0].recordKind, static_cast<int32_t>(XN_ARCHREC_SNAPSHOT));
    XN_CHECK_EQ(back.marks[1].markId, 2);
    XN_CHECK_EQ(back.marks[1].parentMarkId, 1);
    XN_CHECK_EQ(back.marks[1].recordKind, static_cast<int32_t>(XN_ARCHREC_DELTA));
    XN_CHECK_EQ(back.meta.contentBytes, kContentBytes);
    XN_CHECK_EQ(back.meta.createdUnixMs, meta.createdUnixMs);

    /* ── ② 标记枚举（两段式）：容量足够 ⇒ 写计数与内容 ─────────────────── */
    XnArchiveMark marks[4];
    memset(marks, 0, sizeof(marks));
    int32_t nMarks = 999;                            // 哨兵
    XN_CHECK_STATUS(XnArchive_AskMarks(archive.data, archive.bytes, nullptr, marks, 4, &nMarks));
    XN_CHECK_EQ(nMarks, 2);
    XN_CHECK_EQ(marks[0].markId, 1);
    XN_CHECK_EQ(marks[1].parentMarkId, 1);

    /* ── ③ 溢出：**必须写需求数**（容量 1 ⇒ 需求数 2）──────────────────── */
    nMarks = 999;
    XN_CHECK_STATUS_EQ(XnArchive_AskMarks(archive.data, archive.bytes, nullptr, marks, 1, &nMarks),
                       XN_OVERFLOW);
    XN_CHECK_EQ(nMarks, 2);

    /* ── ④ 确定性：两次写归档 ⇒ 逐字节相同 ─────────────────────────────── */
    XnBytes archive2;
    memset(&archive2, 0, sizeof(archive2));
    archive2.structSize = static_cast<int32_t>(sizeof(XnBytes));
    XN_CHECK_STATUS(XnArchive_Write(&meta, &payload, nullptr, arena, &archive2));
    XN_CHECK_EQ(archive2.bytes, archive.bytes);
    XN_CHECK_EQ(memcmp(archive.data, archive2.data, static_cast<size_t>(archive.bytes)), 0);

    /* ── ⑤ 损坏分级：魔数 / 载荷 / 截断 ───────────────────────────────── */
    const int32_t kBufMax = 512;
    uint8_t buf[kBufMax];
    XN_REQUIRE_TRUE(archive.bytes <= kBufMax);
    memcpy(buf, archive.data, static_cast<size_t>(archive.bytes));

    {
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(archive.bytes));
        bad[0] = static_cast<uint8_t>(bad[0] ^ 0xFFu);
        XnArchiveContent c;
        memset(&c, 0, sizeof(c));
        c.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
        c.nMarks = 777;                              // 哨兵
        XN_CHECK_STATUS_EQ(XnArchive_Read(bad, archive.bytes, nullptr, arena, &c),
                           XN_IO_FAULT);
        XN_CHECK_EQ(c.nMarks, 777);
    }
    {
        /* 改**内容区**（第 2 段 = PAYLD）的一个字节 ⇒ 该段 CRC 不符 ⇒ XN_IO_CRC。 */
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(archive.bytes));
        const uint64_t off = static_cast<uint64_t>(buf[64 + 8]) |
                             (static_cast<uint64_t>(buf[64 + 9]) << 8) |
                             (static_cast<uint64_t>(buf[64 + 10]) << 16) |
                             (static_cast<uint64_t>(buf[64 + 11]) << 24) |
                             (static_cast<uint64_t>(buf[64 + 12]) << 32) |
                             (static_cast<uint64_t>(buf[64 + 13]) << 40) |
                             (static_cast<uint64_t>(buf[64 + 14]) << 48) |
                             (static_cast<uint64_t>(buf[64 + 15]) << 56);
        bad[off + 5] = static_cast<uint8_t>(bad[off + 5] ^ 0x3Fu);
        XnArchiveContent c;
        memset(&c, 0, sizeof(c));
        c.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
        c.nMarks = 777;                              // 哨兵
        XN_CHECK_STATUS_EQ(XnArchive_Read(bad, archive.bytes, nullptr, arena, &c),
                           XN_IO_CRC);
        XN_CHECK_EQ(c.nMarks, 777);
    }
    {
        /* 截断 1 字节 ⇒ 容器结构非法。 */
        XnArchiveContent c;
        memset(&c, 0, sizeof(c));
        c.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
        c.nMarks = 777;                              // 哨兵
        XN_CHECK_STATUS_EQ(XnArchive_Read(buf, archive.bytes - 1, nullptr, arena, &c),
                           XN_IO_FAULT);
        XN_CHECK_EQ(c.nMarks, 777);
    }
    {
        /* 损坏的归档：**枚举标记也必须失败**，且不写 `*n`。 */
        uint8_t bad[kBufMax];
        memcpy(bad, buf, static_cast<size_t>(archive.bytes));
        bad[0] = static_cast<uint8_t>(bad[0] ^ 0xFFu);
        nMarks = 999;
        XN_CHECK_STATUS_EQ(XnArchive_AskMarks(bad, archive.bytes, nullptr, marks, 4, &nMarks),
                           XN_IO_FAULT);
        XN_CHECK_EQ(nMarks, 999);
    }

    /* ── ⑥ 参数校验 ───────────────────────────────────────────────────── */
    nMarks = 999;
    XN_CHECK_STATUS_EQ(XnArchive_AskMarks(nullptr, 0, nullptr, marks, 4, &nMarks), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnArchive_AskMarks(archive.data, archive.bytes, nullptr, marks, 4, nullptr),
                       XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnArchive_AskMarks(archive.data, archive.bytes, nullptr, marks, -1, &nMarks),
                       XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnArchive_AskMarks(archive.data, archive.bytes, nullptr, nullptr, 4, &nMarks),
                       XN_BAD_PARAM);
    {
        XnArchiveMeta badMeta = meta;
        badMeta.structSize = static_cast<int32_t>(sizeof(XnArchiveMeta)) + 1;
        XnBytes out;
        memset(&out, 0, sizeof(out));
        out.structSize = static_cast<int32_t>(sizeof(XnBytes));
        XN_CHECK_STATUS_EQ(XnArchive_Write(&badMeta, &payload, nullptr, arena, &out),
                           XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnArchive_Write(&meta, nullptr, nullptr, arena, &out),
                           XN_BAD_PARAM);
    }

    /* ── ⑦ 0.2.0 第 3 项：两个入口的 `limits` 参数（**可空 = 引擎默认**）────
     *   ① **可空 ⇒ 默认路径逐位不变**（枚举结果与回放结果与默认路径一致）；
     *   ② 宿主**收紧** `maxRecords` / `maxBytes` / `maxDepth` ⇒ 必须被拒
     *      （`XN_IO_LIMIT`）且**不改写调用方出参**（`*n` 保持哨兵）、**不改写
     *      入参**（归一化只产生局部副本）；
     *   ③ 宿主**放宽**（超过引擎默认）⇒ **被夹到引擎默认**（"不可放宽到超过
     *      引擎默认"）⇒ 与默认路径**逐位相同**。 */
    {
        XnFormatLimits tight;
        memset(&tight, 0, sizeof(tight));
        tight.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
        tight.maxRecords = 1;                              // 归档有 2 个标记 ⇒ 超限
        tight.maxBytes = 8;                                // 整档字节数远大于 8
        tight.maxDepth = 1;                                // 标记 2 的祖先链深度 = 2

        /* ② 收紧 ⇒ 拒（`XN_IO_LIMIT`）⇒ 出参未改写、入参未被就地改写。 */
        nMarks = 999;
        XN_CHECK_STATUS_EQ(XnArchive_AskMarks(archive.data, archive.bytes, &tight, marks, 4,
                                               &nMarks),
                           XN_IO_LIMIT);
        XN_CHECK_EQ(nMarks, 999);                          // 失败不改写调用方出参
        XN_CHECK_EQ(tight.maxRecords, 1);                  // 入参未被就地改写
        XN_CHECK_EQ(tight.maxBytes, 8);
        XN_CHECK_EQ(tight.maxDepth, 1);

        {
            XnArchiveContent c;
            memset(&c, 0, sizeof(c));
            c.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
            c.nMarks = 777;                                 // 哨兵
            XN_CHECK_STATUS_EQ(XnArchive_ReplayToMark(archive.data, archive.bytes, 2, &tight, arena,
                                                      &c),
                               XN_IO_LIMIT);
            XN_CHECK_EQ(c.nMarks, 777);                    // 失败不改写调用方出参
        }

        /* ③ 放宽 ⇒ 被夹到引擎默认 ⇒ 与默认路径**逐位相同**。 */
        {
            XnFormatLimits loose;
            memset(&loose, 0, sizeof(loose));
            loose.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
            loose.maxRecords = 200000000;                  // > 引擎默认 1e8 ⇒ 被夹
            loose.maxBytes = 4294967296LL;                 // > 引擎默认 2 GiB ⇒ 被夹
            loose.maxDepth = 4096;                         // > 引擎默认 64 ⇒ 被夹

            nMarks = 999;
            XN_CHECK_STATUS(XnArchive_AskMarks(archive.data, archive.bytes, &loose, marks, 4,
                                                &nMarks));
            XN_CHECK_EQ(nMarks, 2);

            XnArchiveContent looseOut;
            XnArchiveContent defaultOut;
            memset(&looseOut, 0, sizeof(looseOut));
            memset(&defaultOut, 0, sizeof(defaultOut));
            looseOut.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
            defaultOut.structSize = static_cast<int32_t>(sizeof(XnArchiveContent));
            XN_CHECK_STATUS(XnArchive_ReplayToMark(archive.data, archive.bytes, 1, &loose, arena,
                                                   &looseOut));
            XN_CHECK_STATUS(XnArchive_ReplayToMark(archive.data, archive.bytes, 1, nullptr, arena,
                                                   &defaultOut));
            XN_CHECK_EQ(looseOut.payload.bytes, defaultOut.payload.bytes);
            XN_REQUIRE_TRUE(looseOut.payload.data != nullptr && defaultOut.payload.data != nullptr);
            XN_CHECK_TRUE(memcmp(looseOut.payload.data, defaultOut.payload.data,
                                 static_cast<size_t>(looseOut.payload.bytes)) == 0);
        }
        XN_NOTE("0.2.0 第 3 项实测：两个入口的 limits 收紧 ⇒ XN_IO_LIMIT 且出参未改写；"
                "放宽 ⇒ 被夹到引擎默认 ⇒ 与默认路径逐位相同");
    }

    XnArena_Destroy(arena);
}
