/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   NcWriter.cpp
 *  模块:   post（L10 后处理） / ncwriter（NC 文本输出与语法自检）
 *  职责:   NC 块的渲染与写出、G8 三层自检、归一化与语义等价比对
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **写出器是"渲染器"而非"决策者"**（`NcWriter.h`）：哪些字该输出由模态判据
 *      决定（`Modal.h`），状态机推进在 `Emitter.h`，本层只把"字列表"渲染成文本并
 *      管住行缓冲、块号与行宽。**本层不出现任何 G/M 码字面量**——所有命令字面量
 *      取自方言表（`Dialect.h`），这是"一条刀轨多机复用"的技术前提。
 *
 *      **数值格式化不经 printf**（`NcWriter.h` 的确定性条款）：`printf` 受 locale
 *      影响（德语 locale 下小数点是逗号），会让同一刀轨在两台机器上产出不同的字节。
 *      故本层自实现定点格式化：**十进制四舍五入、半值远离零**、固定小数位、
 *      负零归一（`-0.000` 输出为 `0.000`）。
 *
 *      **整数字与定点字的分工**（本层裁决，登记于下方"契约缺口"①）：
 *      坐标/角度/半径/圆心偏移（X/Y/Z/A/B/C/R/I/J/K/Q）按方言小数位输出定点；
 *      进给/转速/刀号/补偿号/重复次数/子程序号（F/S/T/D/L/P）按整数输出——这是
 *      控制器事实上的通用约定，且**属于格式化决策而非运动修正**。
 *
 *      **G8 门禁的产物侧判据**（`NcWriter.h` §三层分工）：传统 C++ 门禁看源码查不
 *      出"语法合法但语义错误"的 NC，故本层提供对**产物**的三层判据：① 词法（字符
 *      /数值格式/取值范围）；② 语法（块结构/G 码/M 码/模态闭合）；③ 语义（圆弧
 *      I/J/K 与 R 的**互斥**与自洽、子程序配对、补偿配对、循环配对）。失败必须
 *      报出**行号与块号**，否则使用者无法定位。
 *
 *      **圆弧 I/J/K 与 R 互斥**是本层语义判据的核心：二者同时出现会让控制器按
 *      各自的优先级解释，产出的圆弧**既不是调用方要的，也不是控制器唯一确定的**
 *      ——这是"语法合法但语义错误"的典型。归一化器据此只认一种形式。
 *
 *      **不自动修正运动**（20 篇 §4.3）：单行超长即**报错**，不折行、不截断；坐标
 *      数值不可表达即报错，不静默改精度。
 *
 *      **块元数据的运行期可观测面**（rev6，W137）：块的 `event` / `flags` 由状态机
 *      打标（`Emitter.cpp`），本层此前**只读** `structSize` / `blockNo` / `words` /
 *      `text` ⇒ 消费后即**丢弃** ⇒ 下游**无法在运行期**区分"工位切换行"
 *      （`XN_EV_STATION` / `XN_NC_BLOCK_STATION`）与"程序头基准坐标系声明行"
 *      （`XN_EV_PROGRAM_BEGIN` / `XN_NC_BLOCK_PROGRAM`）⇒ 那两个标签**只在契约层
 *      成立**。本层据此**只读出**：写出器在 `Append` 时把每个**成功写出**的块的
 *      摘要（序号 / 事件 / 标志 / 输出字数）记进一块**分段链式**的存储（存放方式
 *      见下一段），并由 `XnNcWriter_BlockInfo` 交出（调用方预分配；容量不足 ⇒
 *      `XN_OVERFLOW` 并**写出需求数**，**不截断**）。**既有入口与既有结构体一个
 *      字节未改** ⇒ 零布局变化、零破坏；**产出逐字节不变**（摘要不参与渲染）。
 *
 *      **块摘要的存放方式**（rev12，W219）：块摘要是**每块一条**的记录流 ⇒ 它的
 *      **内存足迹**＝"条数 × 每条字节"。改前本层按**公共结构体**（20 字节）逐条
 *      存进一块**按 2 倍增长**的连续数组 ⇒ ① 每条都带两个**可推导**的字段
 *      （`structSize` 是常量、`blockNo` 是块流内下标）⇒ **四成字节是冗余**；
 *      ② 倍增扩容要**整份搬迁** ⇒ 分配字节＝约 **2 倍**最终容量，且旧块**随
 *      Arena 留存**（Arena 无单块释放）⇒ 缺页与带宽双涨。改后：① 内部改存
 *      **紧凑记录**（只存随块变化的三个 `int32` ＝ 12 字节；**公共结构体与公共
 *      头一字未动**）；② 改**分段链式**存储（首段 256 条、每段翻倍 ⇒ 段数
 *      O(log 条数)）⇒ **零搬迁**、分配字节 ≈ **1.3 倍**所需。**宿主看到的摘要
 *      逐条逐字节同款**（取出时按公共布局展开：`structSize` 恒为
 *      `sizeof(XnNcBlockInfo)`、`blockNo` 为块流内 0 起连续序号）。
 *
 *      **文本缓冲的存放方式**（rev13，W224）：NC 文本是**逐块追加**的字节流 ⇒
 *      它的**内存足迹**＝"文本总量 × 倍增的冗余"。改前本层用**一块连续数组**、
 *      **按 2 倍增长**：① 每次扩容都要**整份 `memcpy` 搬迁**；② 倍增的"历代和"
 *      ＝**约 2 倍**最终容量，而 Arena **无单块释放** ⇒ 旧代**全部留存** ⇒
 *      **4.19 MB 的累计流量只装下 1.27 MB 的文本**（缓冲占用**远大于**实际文本
 *      量）；③ 每次扩容都是一笔**大额**分配 ⇒ 分配次数与缺页双涨。改后：
 *      **分段链式 + 几何级数**（首段 4096 字节、每段 ×2）⇒ ① **零搬迁**（段满即
 *      开新段，**旧段原地留用**）；② **段和** ≈ **1.6 倍**实文本（改前的累计 ≈
 *      **3.3 倍**）＋ 末尾物化 1.0 倍 ⇒ **合计 ≈ 2.6 倍**（改前 3.3 倍）⇒ 缓冲
 *      占用**贴近**实际文本量。**代价与处置**：分段后文本**不再连续**，而
 *      `XnNcText::text` 是 **`const char*` 借用视图**（公共头冻结 ⇒ **零 ABI**
 *      ⇒ 不可改成分段视图）⇒ 交出视图前**物化**一份连续副本；**单段且有余量**
 *      ⇒ **原地补 NUL**（**零拷贝、零额外分配**）⇒ **小规模程序与改前逐字节
 *      同款**。**宿主看到的文本逐字节同款**（长度、内容、NUL 结尾均不变）。
 *
 *      **块的字数组缺失 ⇒ 响亮失败**（rev7，W138）：`Append` 此前**只查**形参为
 *      NULL 与 `structSize` 不符 ⇒ 块的 `nWords > 0` 而 `words == nullptr` 时，
 *      渲染层（`RenderBlockTo` 的 `&b->words[i]`）**解引用空指针** ⇒ **宿主可
 *      构造 ⇒ 可崩**。本层补一条**新增覆盖**：该形态 ⇒ `XN_BAD_PARAM`（与本入口
 *      既有的非法输入口径**同款**：形参为 NULL / `structSize` 不符一律
 *      `XN_BAD_PARAM`）⇒ **不崩、不静默当作零词**（静默忽略声明的字数同样是
 *      "自动修正"⇒ 程序与刀路不一致）。判据置于**任何落笔之前**（也在任何分配
 *      之前）⇒ 失败时**块数不增**、**文本逐字节不变**。**既有守卫的判据与错误码
 *      一字不动**（D-102 ①）。
 *
 *      **单遍渲染 + 摘要词条数顺带计数**（rev11，W216）：`Append` 此前是**两遍**
 *      ——① `RenderBlockTo(nullptr, 0, …)` **只算长度**（不落笔）⇒ 每个数值词被
 *      **量化 + 格式化一次**（结果丢掉）；② 再 `RenderBlockTo(buf, …)` **真渲染**
 *      ⇒ 同一个数值**再量化 + 再格式化一次**。而 W137 的块摘要还要**第三遍**：
 *      `CountRenderedWords` 把该块的词条**再遍历一遍**（每词再调一次
 *      `AddressLetter`）只为填 `wordCount`。⇒ 一个块上**同一份数值**被算了三遍。
 *      本层改为**一遍**：`RenderBlockTo` 直接渲染进栈上小缓冲，并**同时**给出
 *      ① **逻辑长度**（恒为逻辑长度，与缓冲装不装得下无关——装不下时只截断**写入**、
 *      计数照走）② **实际写出的词条数**（**顺带**计数 ⇒ 摘要里的 `wordCount` 与
 *      真正写进 NC 的词条数**同源、不可能分叉**）。
 *      **语义逐条不变**（P6：NC 产出**逐字节相同**）：判据与错误码一字未动；
 *      检查顺序未动（不可表达 ⇒ 超长 ⇒ 分配 ⇒ 落笔 ⇒ 记摘要）；Arena 分配尺寸
 *      未动（仍是 `逻辑长度 + 1`、仍 16 字节对齐、仍在"装不下栈缓冲"时才分配）；
 *      摘要内容逐字节未变（计数判据与改前的 `CountRenderedWords` **逐条同款**）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① 整数/定点分界无契约字段：方言表只有 `decimals`（坐标小数位），无"哪些字
 *         按整数输出"的字段。本层按控制器通用约定裁决（见上），登记待裁。
 *      ② 方言表无 WCS（G54 族）命令字面量字段：故工件坐标系号在**写出层**无处
 *         输出。本层不臆造字面量（`NcWriter.h` 明令本层不出现 G/M 码字面量），
 *         WCS 通道由门面（`Post.cpp`）以**坐标数值换算**兜底，登记待裁。
 *      ③ `XnNcWriterOpts.decimals` 的合法区间未在头中给出（`Post.h` 给的是 2..6）：
 *         本层取 [0,6]（0 = 用方言默认），越界按 `XN_BAD_PARAM` 拒绝；与方言
 *         `decimalsMax` 冲突时按 `XN_POST_UNREPRESENTABLE` 报"控制器表达不了"。
 *      ④ **"填默认值"入口是出参，写入 `structSize`**（**裁决**，D-53）：冻结头
 *         `NcWriter.h` 的 `@retval` 对 `XnNcWriter_DefaultOpts` **只列了"空指针"一种
 *         失败**，而 `@param` 的"`structSize` 须为 `sizeof(...)`"是**调用方的前置
 *         约定**。本层据此**写入**正确的 `structSize`（出参自描述），**不**因入参
 *         不匹配而失败——否则零初始化的 `XnNcWriterOpts o{};` 直接得到
 *         `XN_BAD_PARAM`，与同层 `XnModal_DefaultOpts` / `XnDialect_DefaultOpts` /
 *         `XnMacro_DefaultOpts` / `XnEmitter_DefaultOpts` 的"出参写入"口径分裂。
 *         （`XnNcWriter_Begin` / `XnNcWriter_Append` 的 @retval **明列**了
 *         "`structSize` 不符"⇒ 该两条**入参型**入口**仍严格校验**。）
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、math/pos、motion/toolpath、post/post、post/dialect
 *  导出:   XnNcWriter_Create、XnNcWriter_DefaultOpts、XnNcWriter_Begin、
 *          XnNcWriter_Append、XnNcWriter_Finish、XnNcWriter_BlockInfo、
 *          XnNcCheck_Parse、XnNcNormalize、XnNcCompare
 *  不变量: 同一输入（文本 + 方言表 + 选项）经 `XnNcNormalize` 得到逐字段相同的算子
 *          序列；写出的文本以 NUL 结尾且 `bytes` 与实际长度一致；失败路径不改写
 *          调用方出参（`XN_NC_CHECK_*` 的报告除外——它就是失败通道）；**块摘要条数
 *          恒等于已写块数**（摘要只记**成功写出**的块）；**块摘要的 `wordCount`
 *          恒等于该块真正写出的词条数**（与渲染**同源**，W216 起同一次遍历给出）；
 *          **块的字数组缺失**
 *          （`nWords > 0` 而 `words == nullptr`）⇒ **响亮失败且不落笔**
 *  线程:   ctx-confined（写出器实例由调用方独占；方言表只读）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev13 **W224：文本缓冲的**存放方式**改造**（P6 零输出变更）
 *                    ——① 文本缓冲由"**一块连续数组 + 按 2 倍增长 + 整份搬迁**"改为
 *                    "**分段链式 + 几何级数**"（首段 4096 字节、每段 ×2 ⇒ 段数
 *                    O(log 字节数)）⇒ **零搬迁**、**段和** ≈ **1.6 倍**实文本
 *                    （改前累计 ≈ **3.3 倍**：4.19 MB / 1.27 MB）＋ 末尾物化 1.0 倍
 *                    ⇒ **合计 ≈ 2.6 倍**（改前 3.3 倍）；② 因
 *                    `XnNcText::text` 是 **`const char*` 借用视图**（公共头冻结 ⇒
 *                    **零 ABI**）⇒ 交出视图前**物化**一份连续副本（尺寸口径
 *                    `长度 + 1`，与改前**同款**）；**单段且有余量** ⇒ **原地补 NUL**
 *                    （**零拷贝、零额外分配** ⇒ 小规模程序与改前**逐字节同款**）。
 *                    **语义逐条不变**：NC 产出**逐字节不变**；`bytes` 与实际长度
 *                    一致、文本以 NUL 结尾（公共头**不变量**不动）；**失败路径
 *                    不改写调用方出参**（物化失败 ⇒ `XN_OOM` 且 `*out` 未改写）；
 *                    **检查顺序不动**（不可表达 ⇒ 超长 ⇒ 分配 ⇒ 落笔 ⇒ 记摘要）。
 *                    **零 ABI**：公共头**一字未动**。
 *      2026-10-22  rev12 **W219：块摘要存储的**存放方式**改造**（P6 零输出变更）
 *                    ——① 内部记录由**公共结构体**（20 字节）改为**紧凑记录**
 *                    （12 字节：只存随块变化的 `event` / `flags` / `wordCount`；
 *                    `structSize` 与 `blockNo` 改由**位置**算出）；② 存储由
 *                    "**一块连续数组 + 按 2 倍增长 + 整份搬迁**"改为"**分段链式
 *                    + 几何级数**"（首段 256 条、每段翻倍 ⇒ 段数 O(log 条数)）
 *                    ⇒ **零搬迁**、分配字节 ≈ **1.3 倍**所需（改前约 2 倍）；
 *                    ③ `XnNcWriter_BlockInfo` 按**公共布局**逐段展开（展开进
 *                    **调用方预分配**的数组 ⇒ **零额外分配**）。**语义逐条不变**：
 *                    摘要条数恒等于已写块数；每条的 `structSize` / `blockNo` /
 *                    `event` / `flags` / `wordCount` **逐条逐字节同款**；
 *                    `XN_OVERFLOW` + 需求数 + 数组逐字节未改写 的两段式失败
 *                    契约**一字未动**；**失败路径不改写调用方出参**；**NC 产出
 *                    逐字节不变**（摘要不参与渲染）。**零 ABI**：公共头**一字
 *                    未动**。
 *      2026-10-22  rev11 **W216：`Append` 的写出器热路径**单遍化**（P6 零输出变更）
 *                    ——① `RenderBlockTo` **一趟**给出**逻辑长度**（`len` 恒为逻辑
 *                    长度，与缓冲装不装得下无关）与**实际写出的词条数**（`wordCount`
 *                    出参，**顺带**计数）；② `Append` 由"先算长度（不落笔）→ 再渲染"
 *                    的**两遍**改为"**直接渲染进栈上小缓冲**"的**一遍**（块长超过栈
 *                    缓冲时**才**改走 Arena 并重渲染，**分配尺寸与改前逐字节同**）；
 *                    ③ W137 的块摘要 `wordCount` 改为**取渲染遍顺带给出的计数**
 *                    ⇒ **删掉** `CountRenderedWords` 那**第三遍**词条遍历。
 *                    **语义逐条不变**：判据与错误码一字未动（不可表达 ⇒
 *                    `XN_POST_UNREPRESENTABLE` ＋ `fault=XN_POST_LIMIT`；超长 ⇒
 *                    不可表达，不折行不截断）；**检查顺序未动**（不可表达 ⇒ 超长 ⇒
 *                    分配 ⇒ 落笔 ⇒ 记摘要）⇒ "块太长 + Arena 耗尽"这组输入的返回码
 *                    与改前**同款**；**Arena 分配次数与尺寸逐条同款**；摘要内容
 *                    **逐字节未变**（计数判据与改前 `CountRenderedWords` 同款：整块
 *                    文本 ⇒ 0；字面量词**有文本**才计数；数值词**有地址字母**才计数）
 *                    ⇒ **NC 产出逐字节不变**（demo stdout sha256 与 3 份 NC 产物
 *                    逐字节对照为证）。**零 ABI**：公共头**一字未动**。
 *      2026-10-22  rev10 **W198（续）：清掉 `XnNcOp` 枚举字段的**残余读点**
 *                    （D-109 ③）——`XnNcCompare` 收的是**调用方给的**两份
 *                    `XnNcNorm`，其 `ops[]` 是**宿主自有的** `XnNcOp` 数组 ⇒
 *                    `kind` / `motion` / `plane` / `comp` 属**引擎外**的值 ⇒
 *                    越界值**一读即 UB** ⇒ 等价性比对判据里"先读再判"的那一处
 *                    **自身**成了缺陷（且差异类别会**静默误判** ⇒ 漏报 ⇒ 过切侧，
 *                    D-98）。处置：四个字段改**按位取值**（`sEnumRaw`；本 TU 既有
 *                    助手）后**按整数值**比。**判据与错误码一字未动**（D-102 ①：
 *                    差异类别 `XN_NC_DIFF_KIND` / `XN_NC_DIFF_MODAL` 与返回码
 *                    `XN_OK` 逐条不变）⇒ **合法路径逐位不变**。**零 ABI**：公共头
 *                    **一字未动**。
 *      2026-10-21  rev9  **W198：清掉 `XnDialectToken.word` / `XnNcWord.kind` 的
 *                    **残余读点**（D-109 ③）**——`XnDialectToken` 是**公共结构体**、
 *                    宿主**可构造**（方言表由宿主注册）⇒ 属**引擎外**的值 ⇒ 越界值
 *                    **一读即 UB**。处置：字序模板的**终止标记判定**（**2** 处）与
 *                    `XnNcWord.kind` 的 F 字判定（**1** 处）一律改**按位取值**
 *                    （`sEnumRaw`；本 TU 的**前置声明**前移到本文件上方 ⇒ 先于
 *                    使用点可见）。**判据与错误码一字未动**（D-102 ①）⇒ **合法路径
 *                    逐位不变**。**零 ABI**：公共头**一字未动**。
 *      2026-10-21  rev8  **W170：定点量化与生效 decimals 的算式提成共享实现**
 *                     （层内内部头 `<Post/Format.h>`）——① `FormatValue` 的量化算术
 *                     改调共享实现（**语义逐条不变** ⇒ NC 产出**逐字节不变**）；
 *                     ② 生效 decimals 的算式与两道检查改调共享实现 ⇒ 与判据侧
 *                     （钻削支路的旋转模态判据）**共用同一份** ⇒ 「写出的分辨率」
 *                     与「比较用的分辨率」**不可能**分叉。**既有入口与既有结构体
 *                     一个字节未改** ⇒ 零 ABI。
 *      2026-10-21  rev7  **块的字数组缺失 ⇒ 响亮失败**（W138）：`XnNcWriter_Append`
 *                     新增一条**新增覆盖**——`nWords > 0` 而 `words == nullptr` ⇒
 *                     `XN_BAD_PARAM`（**与既有的非法输入口径同款**：形参为 NULL /
 *                     `structSize` 不符一律 `XN_BAD_PARAM`；**不新造码**、**不改既有
 *                     码的语义**）。**改前实测**：该形态 ⇒ 渲染层 `&b->words[i]`
 *                     **解引用空指针** ⇒ **宿主可构造 ⇒ 可崩**。判据置于**任何落笔
 *                     之前**（也在任何分配之前）⇒ 失败时**块数不增**、**文本逐字节
 *                     不变**、**摘要数组逐字节未改写**。**既有守卫的判据与错误码
 *                     一字不动**（D-102 ①）⇒ 本条是**新增覆盖**。
 *      2026-10-21  rev6  **块元数据的运行期可观测面**（W137 / D-158 ②）：写出器在
 *                     `Append` 时**只读出**每个成功写出块的摘要（事件 / 标志 / 输出
 *                     字数 / 0 起连续序号），由新入口 `XnNcWriter_BlockInfo` 交出
 *                     （调用方预分配；容量不足 ⇒ `XN_OVERFLOW` + **写出需求数**，
 *                     摘要数组**逐字节未改写**；零块 ⇒ 成功、需求数 0）。
 *                     **既有入口与既有结构体一个字节未改** ⇒ 零布局变化、零破坏；
 *                     **产出逐字节不变**（摘要不参与渲染）；**零新枚举值**。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev1  初版（W23a 实现组：渲染器 + G8 三层自检 + 归一化 + 比对）
 *      2026-10-20  rev2  `XnNcWriter_DefaultOpts` 改为**写入** `structSize`（D-53）：
 *                     与同层其余四个 `*_DefaultOpts` 的出参口径统一
 *      2026-10-20  rev4  **W88：D-94 第三类浮点入参审计（Post 批，族级）**：
 *                     `XnNcOp` 的八个 double（`end.x/y/z`、`center.x/y/z`、
 *                     `radius`、`feed`、`rpm`）经 `XnNcNorm.ops` 的**指针数组**
 *                     间接到达 `XnNcCompare` ⇒ 门禁**静态不可逐字段枚举** ⇒ 按
 *                     **族级**登记；本层在**消费端**补逐字段 `isfinite` 守卫 ⇒
 *                     非有限 ⇒ `XN_BAD_PARAM`（置于 `*out = r;` **之前** ⇒ 出参
 *                     哨兵未改写）。**要害**：判据 `fabs(a - b) > 1e-6` 与 NaN
 *                     的比较恒为 false ⇒ **差异被静默漏报** ⇒ 两份不同的程序被
 *                     判"逐算子等价" ⇒ **G8 语义等价门禁被架空** ⇒ 过切。
 *                     `XnNcWord.value` 的既有守卫（`FormatValue` 的 `isfinite`
 *                     ⇒ `XN_POST_UNREPRESENTABLE`）**判据与错误码原样保留**。
 *      2026-10-20  rev5  **W98：三个盲区收口（`XnNcOp` / `XnNcWord` 族级审计）**
 *                     ——查实与订正（**只改注释与新增一处守卫，零 ABI**）：
 *                     ① **W88 的族级登记并未落盘**：`tools/structfloat-audit.txt` 里
 *                        `XnNcOp` / `XnNcWord` 的族级条目**实测为零** ⇒ 两者在门禁
 *                        里**仍是未覆盖的盲区**（D-103「盲区必须可见」⇒ 不虚登记）
 *                        ⇒ 本批给出**族级建议行**，交负责人登记。
 *                     ② **字段数订正**：`XnNcOp` 的浮点承载是**九个** double
 *                        （`end.x/y/z` + `center.x/y/z` + `radius` + `feed` + `rpm`），
 *                        W88 的 rev4 注释写作"八个"是**漏计一个**（消费端守卫本身
 *                        `OpFinite` 一直是九个，判据与错误码**未变** ⇒ D-102 ①）。
 *                     ③ **产出端补守卫**（本批唯一的代码改动）：`XnNcNormalize` 的
 *                        **数块遍**（文本本来就要解析两遍）加 `sNormWordsFinite`
 *                        ⇒ 非有限 ⇒ `XN_BAD_PARAM`，**置于任何分配与任何落笔之前**
 *                        ⇒ 失败时 `*out` 逐字节未改写。**改前实测**：NC 文本里的
 *                        400 位数字 ⇒ 词法层无位数上限 ⇒ 归一**返回 XN_OK** 且算子
 *                        的 `end.x = +Inf` ⇒ **垃圾从产出端就交给了调用方**（消费端
 *                        `OpFinite` 只兜住 `XnNcCompare` 一条路）。**只报错、绝不修正**。
 *                        ⚠️ **公共头契约缺口**：`include/XN/Post/NcWriter.h` 的
 *                        `XnNcNormalize` 的 `@retval` 只写了"形参为 NULL 或
 *                        `structSize` 不符"⇒ 本条新增拒绝**未在头文件登记**
 *                        （公共头冻结 ⇒ 交负责人裁决，本批只在文件头登记）。
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"

#include <Post/Format.h>

#include <math.h>
#include <string.h>

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// **前置声明**（定义见本文件下方"G8 三层自检"节）：本文件有三处**读宿主给的
// 方言表字种类**（`XnDialectToken.word` / `XnNcWord.kind`）的读点，位于**定义
// 之前** ⇒ 先声明（W137 已为 `block->event` 做过同样的前置声明）。
template <typename E>
int32_t sEnumRaw(const E& e);

// ── 块摘要的内部表示（W219）──────────────────────────────────────────────────
//
// **为什么不用公共结构体直接存**：公共结构体每条 **20 字节**，而其中
// `structSize` 是**常量**（恒为 `sizeof(XnNcBlockInfo)`）、`blockNo` 是**块流内
// 的下标**（由位置决定）⇒ 真正随块变化的只有 `event` / `flags` / `wordCount`
// 三个 `int32` ⇒ 内部存 **12 字节**即可 ⇒ **足迹降四成**。**零 ABI**：公共结构体
// 与公共头**一字未动**；取出时按公共布局**逐字段展开** ⇒ 宿主看到的每条摘要
// **逐字节同款**。
struct XnNcInfoRec {
    int32_t event;      ///< 块事件（按位取值；**不截断**）
    int32_t flags;      ///< 块标志位掩码（**不截断**）
    int32_t wordCount;  ///< 该块写出的输出字数（整块文本 ⇒ 0）
};

/// 块摘要存储的**一段**（段内记录连续；段间由写出器的段表串联 ⇒ **不搬迁**）。
struct XnNcInfoSeg {
    XnNcInfoRec* recs;   ///< 本段记录数组（Arena 分配；零初始化）
    int64_t     count;  ///< 本段**已用**记录数
    int64_t     cap;    ///< 本段容量（记录数）
};

/// 段表上界（W219）：**几何级数 ⇒ 段数是 O(log 条数)**（首段 256 条、每段翻倍
/// ⇒ 32 段可容 `256 × (2^32 − 1)` ≈ 1.1e12 块 ⇒ 远超任何真实 NC 程序的规模）
/// ⇒ 上界**实际不可达**；真到了上界 ⇒ `XN_OOM`（与 Arena 耗尽**同款**的失败码
/// ⇒ **不新造码**、**不新造语义**）。
constexpr int32_t kInfoMaxSegs = 32;

/// 摘要**首段**容量（记录数；W219）：小规模程序（几十块）只占**一段** ⇒ 与改前
/// 的初始容量（32 条）同一量级 ⇒ **小规模不退化**。
constexpr int64_t kInfoFirstSeg = 256;

/// 文本缓冲的**一段**（段内连续；段间由写出器的段表串联 ⇒ **不搬迁**）。
struct XnNcTextSeg {
    char*   data;   ///< 本段字节区（Arena 分配；零初始化）
    int64_t used;   ///< 本段**已用**字节数
    int64_t cap;    ///< 本段容量（字节）
};

/// 文本缓冲**首段**容量（字节；W224）：**与改前的初始容量同款**（4096 字节）⇒
/// 小规模程序（文本 ≤ 4 KB）的分配足迹**逐字节同款**（1 笔 4096 B）⇒ 不退化。
constexpr int64_t kTextFirstSeg = 4096;

/// 文本段容量的**几何级数**（W224）：每段 **×2**（与**块摘要存储**同款：每段翻倍）。
///
/// @note **为什么 ×2 就够、且是唯一"跨规模档都不亏"的选择**（实测见报告）：
///       ① **倍增的"历代和"**＝`4096 × (2^m − 1)`（m ＝ 代数）⇒ 连续数组的**累计
///       分配**是**最终容量的 2 倍**；改成分段链式后累计＝`4096 × (2^n − 1)`
///       （n ＝ 段数）⇒ **整整省掉一代**（那一代＝最终容量）⇒ 这才是"倍增搬迁"
///       改造的**主要来源**；② 末尾的**连续化拷贝**要付 `长度 + 1` 字节 ⇒ 净收益
///       ＝「末代容量 − 文本长度」⇒ **恒 ≥ 0**（末代容量 ∈ (长度, 2×长度]）⇒
///       **任何规模档都不比改前更差**；③ 底数**取 2**（不取 3/4）⇒ 实测三个规模档
///       （small/medium/large）**全部下降**（底数 3 ⇒ small 与 large 两档**反升**）
///       ⇒ **底数是本波最敏感的参数 ⇒ 由实测选定，不靠估计**。
constexpr int64_t kTextSegFactor = 2;

/// 文本段表上界（W224）：32 段 × 几何级数 ⇒ 文本上界 ≈
/// `4096 × (2^32 − 1)` ≈ 1.76e13 字节 ⇒ **远超任何真实 NC 程序的规模**
/// ⇒ 上界**实际不可达**；真到了上界 ⇒ `XN_OOM`（与 Arena 耗尽**同款**的失败码
/// ⇒ **不新造码**、**不新造语义**）。
constexpr int32_t kTextMaxSegs = 32;

/// 写出器本体（不透明类型 `XnNcWriter` 的私有布局；公共头只前置声明）
struct XnNcWriter {
    XnArena*              arena;    ///< 所属 Arena
    const XnDialectTable* dialect;  ///< 方言表（只读借用）
    int32_t               decimals; ///< 生效坐标小数位
    int32_t               maxLen;   ///< 生效单行上限（<=0 = 不限）
    int32_t               lineNo;   ///< 行号策略（1 = 输出 N 块号）
    int32_t               noStart;  ///< 块号起始值
    int32_t               noStep;   ///< 块号增量
    int32_t               metric;   ///< 1 = 公制（0 = 英制，换算只在此发生）
    XnNcTextSeg           textSegs[kTextMaxSegs]; ///< 文本缓冲**段表**（几何级数 ⇒ 段数 O(log 字节数)）
    int32_t               nTextSegs;             ///< 已开段数
    int32_t               textCur;               ///< 当前写入段下标（段满即开新段 ⇒ 恒 < nTextSegs）
    int64_t               textLen;               ///< 已写文本总字节数（= 各段 used 之和）
    const char*           textView;              ///< 宿主可见的**连续**文本（`Finish` 时确定；借用视图）
    int32_t               nBlocks;  ///< 已写块数
    int32_t               nLines;   ///< 已写行数
    int32_t               begun;    ///< 是否已 Begin
    int32_t               finished; ///< 是否已 Finish
    XnNcInfoSeg           infoSegs[kInfoMaxSegs]; ///< 块摘要**段表**（几何级数 ⇒ 段数 O(log 条数)）
    int32_t               nInfoSegs;             ///< 已开段数
    int64_t               infoCapTotal;          ///< 段表总容量（记录数）
};

namespace {

// ── 常量 ────────────────────────────────────────────────────────────────
// ★ 文本缓冲的初始容量**不再本地定义**：W224 起它由**文本段表**的
//   `kTextFirstSeg`（文件上方，与段表同处）承担 ⇒ **只有一份**。
constexpr int32_t kMaxWords = 48;      ///< 单块最大词数（防御上限）
// ★ 小数位上下限**不再本地定义**：它们与定点量化、生效 decimals 的算式同属
//   `<Post/Format.h>`（层内内部头）⇒ **只有一份** ⇒ 两侧**不可能**漂移。
constexpr double kUnitInch = 25.4;     ///< 毫米→英寸换算因子
constexpr double kEps = 1e-6;          ///< 等价性比较容差（`NcWriter.h` 的 1e-6）
constexpr double kGeomTol = 1e-3;      ///< 圆弧几何自洽容差（mm）
constexpr int32_t kCodeMax = 128;      ///< 可登记的 G/M 码上限

/// 解析出的一个词
struct XnNcParsedWord {
    char    letter;  ///< 地址字母（'G'/'M'/'X'…；'\0' = 纯数值）
    int32_t isCode;  ///< 非 0 = 本词是 G/M 码（`value` 为码号）
    int32_t isNum;   ///< 非 0 = 本词带数值
    double  value;   ///< 数值
    int32_t col;     ///< 列号（1 起）
};

/// 解析出的一行（= 一个块）
struct XnNcLine {
    int32_t              line;    ///< 行号（1 起）
    int32_t              blockNo; ///< 行首 N 块号（0 = 无）
    int32_t              nWords;  ///< 词数
    XnNcParsedWord       words[kMaxWords]; ///< 词序列
};

/// 自检失败信息
struct XnNcErr {
    XnNcCheckLevel level;   ///< 失败层
    XnNcCheckCode  code;    ///< 失败码
    int32_t        line;    ///< 行号
    int32_t        blockNo; ///< 块号
    int32_t        col;     ///< 列号
    const char*   message; ///< 描述（静态字面量，恒非 NULL）
};

/// 解析结果
struct XnNcParseResult {
    int32_t nLines;    ///< 非空行（块）数
    int32_t errCode;   ///< 0 = 无词法错误；否则为 `XnNcCheckCode`
    int32_t errLine;   ///< 词法错误所在行
    int32_t errCol;    ///< 词法错误所在列
    const char* errMsg;///< 词法错误描述
};

/// 三维距离。
double dist3(double dx, double dy, double dz) {
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/// 判定一个规范化算子的**全部浮点字段**是否有限。
///
/// @param op 规范化算子（只读）。
/// @return 全有限返回 true。
/// @note `XnNcOp` 的**九个** double（`end.x` / `end.y` / `end.z` / `center.x` /
///       `center.y` / `center.z` / `radius` / `feed` / `rpm`；W88 的注释写作
///       "八个"是**漏计一个**，本批订正）经 `XnNcNorm.ops` 的**指针数组**间接到达
///       ⇒ 门禁的**清单**枚举不到它们（B 类盲区 ⇒ 族级登记的第三态，见
///       `tools/structfloat.py`）⇒ 按**族级**审计。
/// @note ⚠️ **W88 声称的"已按族级登记"并未落盘**：`tools/structfloat-audit.txt` 里
///       `XnNcOp` / `XnNcWord` 的族级条目**为零**（本批 W98 实测）⇒ 该结构体在门禁
///       里**仍是未覆盖的盲区**。本批已给出族级**建议行**（交负责人登记）；在登记
///       之前门禁**如实红着**（D-103「盲区必须可见」⇒ 不虚登记）。
/// @note **只判非有限**：`radius <= 0`、`feed <= 0` 等**值域**判据归比较入口的
///       既有判据，本函数**不碰**（不夹值、不换缺省 ⇒ 自动修正，`00 篇` §3.3 禁）。
bool OpFinite(const XnNcOp& op) {
    return isfinite(op.end.x) && isfinite(op.end.y) && isfinite(op.end.z) &&
           isfinite(op.center.x) && isfinite(op.center.y) && isfinite(op.center.z) &&
           isfinite(op.radius) && isfinite(op.feed) && isfinite(op.rpm);
}

/// 判定一行里**归一器真正消费**的那些词，其数值是否全部有限。
///
/// @param ln 解析出的一行（只读）。
/// @return 全有限返回 true。
/// @note **只判被消费的词**：`N` 块号与本归一器不读的地址字**不参与**任何算子
///       字段 ⇒ **不判**（D-94 的「只判真读到的分量」口径 ⇒ 不误拒合法调用方）。
/// @note **为什么需要它（产出端）**：词法层的数字累积**无位数上限**
///       （`ParseLine` 的 `ip = ip * 10.0 + d`）⇒ 数百位的数字把 `double` 累成
///       `±Inf` ⇒ 归一算子的 `end` / `center` / `radius` / `feed` / `rpm` 会带
///       非有限值 ⇒ **产出端**就把垃圾交给调用方（消费端 `OpFinite` 只兜住了
///       `XnNcCompare` 一条路）。**只报错、绝不修正**（不夹值、不换缺省）。
bool sNormWordsFinite(const XnNcLine& ln) {
    for (int32_t i = 0; i < ln.nWords; ++i) {
        const XnNcParsedWord& w = ln.words[i];
        if (w.isCode == 0) {
            switch (w.letter) {
            case 'X': case 'Y': case 'Z':         // 坐标
            case 'I': case 'J': case 'K':         // 圆心增量
            case 'R':                            // 圆弧半径
            case 'F': case 'S':                   // 进给 / 转速
            case 'T': case 'O':                   // 刀号 / 程序号（按 int32 读取）
                break;
            default:
                continue;                        // 未被消费的词：不判
            }
        }
        if (!isfinite(w.value)) {
            return false;
        }
    }
    return true;
}

// ── 数值格式化（不经 printf；半值远离零；负零归一）───────────────────────

/// 把无符号整数写成十进制。
/// @return 写入字符数。
int32_t WriteU64(char* buf, uint64_t v) {
    char tmp[24];
    int32_t k = 0;
    if (v == 0U) {
        buf[0] = '0';
        return 1;
    }
    while (v > 0U) {
        tmp[k] = static_cast<char>('0' + static_cast<int32_t>(v % 10U));
        ++k;
        v /= 10U;
    }
    for (int32_t i = 0; i < k; ++i) {
        buf[i] = tmp[k - 1 - i];
    }
    return k;
}

/// 定点格式化。
/// @param decimals 小数位（0 = 整数）。
/// @param integral 非 0 = 强制整数输出（忽略 decimals）。
/// @return 写入字符数；0 = 失败（值非有限或越界）。
/// @note ★ **W170**：量化算术**不再本地实现** ⇒ 改调共享实现
///       （`<Post/Format.h>` 的 `xn_post_format::Quantize`）⇒ 「写出的文本」与
///       「判据侧比较用的量化值」**在算术层面就是同一次计算** ⇒ **不可能漂移**。
///       **既有语义逐条保持不变**：① 非有限 ⇒ 失败（返回 0）；② `dec` 越界 ⇒
///       失败；③ **先乘后舍**；④ **逢半远离零**；⑤ **负零归一**（舍入后幅值为 0
///       ⇒ 不带负号）；⑥ **小数位恒定**（补零 ⇒ 同值不会异形）。
///       ⇒ **NC 产出逐字节不变**（本波以 demo 的 sha256 逐字节对照证明）。
int32_t FormatValue(char* buf, int32_t cap, double value, int32_t decimals,
                    int32_t integral) {
    const int32_t dec = integral ? 0 : decimals;
    xn_post_format::XnPostFixed fx;
    if (xn_post_format::Quantize(value, dec, &fx) == 0) {
        return 0;
    }
    // 量化值 `units` 是**带符号**的；幅值取绝对值（负零已在量化时归一 ⇒ 0）。
    const int32_t neg = (fx.units < 0) ? 1 : 0;
    const uint64_t n = static_cast<uint64_t>(neg ? -fx.units : fx.units);
    const uint64_t p10 = static_cast<uint64_t>(fx.scale);
    const uint64_t ip = n / p10;
    uint64_t fp = n - (n / p10) * p10;

    int32_t k = 0;
    if (neg != 0) {
        if (k >= cap) {
            return 0;
        }
        buf[k] = '-';
        ++k;
    }
    k += WriteU64(buf + k, ip);
    if (dec > 0) {
        if (k + 1 + dec > cap) {
            return 0;
        }
        buf[k] = '.';
        ++k;
        for (int32_t i = dec - 1; i >= 0; --i) {
            buf[k + i] = static_cast<char>('0' + static_cast<int32_t>(fp % 10U));
            fp /= 10U;
        }
        k += dec;
    }
    return k;
}

/// 取地址字对应的 ISO 6983 字母（**固定，不随方言变**）。
/// @return 字母；`XN_DIALECT_WORD_NONE` 返回空串（= 字面量）。
///
/// @note **枚举读取口径（D-109 ③）**：`w` 是**公共结构体 `XnNcWord` 的字段**、
/// 宿主**可构造**（`XnNcWriter_Append` 收宿主给的 `XnNcBlock`，其 `words` 由宿主
/// 填）⇒ 属**引擎外**的值 ⇒ 越界值**一读即 UB**。形参取 **const 引用** ⇒ 调用点
/// **不触发** lvalue-to-rvalue 转换；体内**按位取值**（`sEnumRaw`）⇒ 域外值落到
/// `default`（返回空串 ⇒ 该字不渲染）⇒ 与改前**逐位同结果**（改前是 UB 下的
/// "通常结果"）。
const char* AddressLetter(const XnDialectWord& w) {
    switch (sEnumRaw(w)) {                      // **按位取值**（不读枚举值）
        case XN_DIALECT_WORD_X:    return "X";
        case XN_DIALECT_WORD_Y:    return "Y";
        case XN_DIALECT_WORD_Z:    return "Z";
        case XN_DIALECT_WORD_A:    return "A";
        case XN_DIALECT_WORD_B:    return "B";
        case XN_DIALECT_WORD_C:    return "C";
        case XN_DIALECT_WORD_R:    return "R";
        case XN_DIALECT_WORD_Q:    return "Q";
        case XN_DIALECT_WORD_P:    return "P";
        case XN_DIALECT_WORD_F:    return "F";
        case XN_DIALECT_WORD_S:    return "S";
        case XN_DIALECT_WORD_T:    return "T";
        case XN_DIALECT_WORD_D:    return "D";
        case XN_DIALECT_WORD_I:    return "I";
        case XN_DIALECT_WORD_J:    return "J";
        case XN_DIALECT_WORD_K:    return "K";
        case XN_DIALECT_WORD_L:    return "L";
        case XN_DIALECT_WORD_PROG: return "O";
        default:                   return "";
    }
}

/// 判定该地址字按整数输出（见文件头"整数字与定点字的分工"）。
/// @return 非 0 = 按整数输出。
///
/// @note **枚举读取口径（D-109 ③）**：形参取 **const 引用** + 体内**按位取值**
/// ⇒ 对越界值定义良好（域外值 ⇒ 非整数字 ⇒ 与改前**逐位同结果**）。
int32_t IsIntegralWord(const XnDialectWord& w) {
    switch (sEnumRaw(w)) {                      // **按位取值**（不读枚举值）
        case XN_DIALECT_WORD_F:
        case XN_DIALECT_WORD_S:
        case XN_DIALECT_WORD_T:
        case XN_DIALECT_WORD_D:
        case XN_DIALECT_WORD_L:
        case XN_DIALECT_WORD_P:
            return 1;
        default:
            return 0;
    }
}

/// 判定该地址字是长度量（英制时需换算）。
/// @return 非 0 = 长度量。
///
/// @note **枚举读取口径（D-109 ③）**：形参取 **const 引用** + 体内**按位取值**
/// ⇒ 对越界值定义良好（域外值 ⇒ 非长度字 ⇒ 与改前**逐位同结果**）。
int32_t IsLengthWord(const XnDialectWord& w) {
    switch (sEnumRaw(w)) {                      // **按位取值**（不读枚举值）
        case XN_DIALECT_WORD_X:
        case XN_DIALECT_WORD_Y:
        case XN_DIALECT_WORD_Z:
        case XN_DIALECT_WORD_R:
        case XN_DIALECT_WORD_I:
        case XN_DIALECT_WORD_J:
        case XN_DIALECT_WORD_K:
        case XN_DIALECT_WORD_Q:
            return 1;
        default:
            return 0;
    }
}

// ── 文本缓冲管理 ────────────────────────────────────────────────────────

/// 开一个新的文本段（**几何级数**：首段 `kTextFirstSeg` 字节、其后每段 ×2）。
/// @return XN_OK / XN_OOM
///
/// @note **W224**：改前是"**一块连续数组 + 按 2 倍增长**"⇒ 每次扩容都要
///       **整份 `memcpy` 搬迁**⇒ ① 累计分配字节＝倍增的"历代和"＝**约 2 倍**
///       最终容量（4 KB+8 KB+…+2 MB ＝ 4.19 MB，而实文本仅 1.27 MB ⇒ **缓冲
///       占用远大于实际文本量**）；② 每次扩容都是一笔**大额**分配（⇒ 新开 Arena
///       块 ⇒ 分配次数与缺页双涨）；③ 搬迁＝反复**读旧写新**。
///       改后：**段表 + 几何级数**（首段 `kTextFirstSeg` 字节、每段 ×2）⇒
///       ① **零搬迁**（段满即开新段，**旧段原地留用**）；② **段和** ≈ **1.6 倍**
///       实文本（改前累计 ≈ **3.3 倍**：4.19 MB / 1.27 MB）＋ 末尾物化 1.0 倍
///       ⇒ **合计 ≈ 2.6 倍**（改前 3.3 倍）。
/// @note **失败契约不变**：Arena 分配失败 ⇒ `XN_OOM`，且**一个字节都不写**
///       （既有输出逐字节不变，也不留"写了块却没文本"的半截状态）。
XnStatus OpenTextSegment(XnNcWriter* w) {
    if (w->nTextSegs >= kTextMaxSegs) {
        return XN_OOM;                  // 段表上界（几何级数 ⇒ 实际不可达）
    }
    // 新段容量＝**几何级数**：首段 `kTextFirstSeg`，其后每段 ×2。
    const int64_t cap = (w->nTextSegs == 0)
                      ? kTextFirstSeg
                      : (w->textSegs[w->nTextSegs - 1].cap * kTextSegFactor);
    char* data = nullptr;
    XnStatus st = XnArena_Alloc(w->arena, cap, 16,
                                 reinterpret_cast<void**>(&data));
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    XnNcTextSeg& seg = w->textSegs[w->nTextSegs];
    seg.data = data;
    seg.used = 0;
    seg.cap = cap;
    ++w->nTextSegs;
    return XN_OK;
}

/// 确保文本缓冲能再放下 `len` 字节（**分段链式**；段满才开新段）。
/// @return XN_OK / XN_OOM
///
/// @note **"先备后写"**：需要的**新段全部先分配**（失败 ⇒ `XN_OOM`）**再落笔**
///       ⇒ 失败时**一个字节都不写**（与改前 `EnsureCapacity` 同款：改前也是
///       "先扩容成功、再 memcpy"）。
/// @note **跨段可 spill**：当前段的**剩余**空间先被用满，**再**写进新段 ⇒ 除
///       **末段**外，每段都是**满的** ⇒ 累计分配 ≈ 实文本（而非"每段都浪费尾巴"）。
XnStatus EnsureTextCapacity(XnNcWriter* w, int64_t len) {
    int64_t avail = 0;
    if (w->nTextSegs > 0) {
        const XnNcTextSeg& seg = w->textSegs[w->textCur];
        avail = seg.cap - seg.used;
    }
    while (avail < len) {
        XnStatus st = OpenTextSegment(w);
        if (!XN_SUCCEEDED(st)) {
            return st;                  // 一个字节都不写
        }
        avail += w->textSegs[w->nTextSegs - 1].cap;
    }
    return XN_OK;
}

/// 向文本缓冲追加字节（**跨段**：当前段写满后 spill 进下一段）。
/// @return XN_OK / XN_OOM
XnStatus BufferAppend(XnNcWriter* w, const char* data, int64_t len) {
    if (len <= 0) {
        return XN_OK;
    }
    XnStatus st = EnsureTextCapacity(w, len);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    int64_t off = 0;
    int32_t idx = w->textCur;
    while (off < len) {
        XnNcTextSeg& seg = w->textSegs[idx];
        if (seg.used >= seg.cap) {      // 当前段已满 ⇒ 跳到下一段（已备好）
            ++idx;
            continue;
        }
        const int64_t room = seg.cap - seg.used;
        const int64_t n = (room < (len - off)) ? room : (len - off);
        memcpy(seg.data + seg.used, data + off, static_cast<size_t>(n));
        seg.used += n;
        off += n;
    }
    w->textCur = idx;
    w->textLen += len;
    return XN_OK;
}

/// 把分段文本**连续化**（宿主可见的 `text` 是**连续**的借用视图 ⇒ 必须有一段
/// 连续内存）。
/// @return XN_OK / XN_OOM
///
/// @note **W224**：分段链式的**代价**是"文本不再连续"⇒ 而 `XnNcText::text` 是
///       **`const char*` 借用视图**（公共头冻结 ⇒ **零 ABI** ⇒ 不能改成段表）
///       ⇒ 必须在交出视图前**物化**一份连续副本（**长度 + 1**：与改前
///       `EnsureCapacity(w->len + 1)` **同款**的尺寸口径）。
/// @note **小规模零拷贝**：文本**只占一段**且该段**有余量**（`used < cap`）⇒
///       原地补 NUL 即可（**零额外分配、零拷贝**）⇒ 与改前**逐字节同款**。
/// @note **失败契约不变**：Arena 分配失败 ⇒ `XN_OOM`，且**不改写调用方出参**
///       （`Finish` 在物化失败时**直接返回**，`*out` 逐字节未改写）。
XnStatus MaterializeText(XnNcWriter* w) {
    const int64_t len = w->textLen;
    if ((w->nTextSegs == 1) && (w->textSegs[0].used < w->textSegs[0].cap)) {
        w->textSegs[0].data[len] = '\0';       // 原地补 NUL（零拷贝）
        w->textView = w->textSegs[0].data;
        return XN_OK;
    }
    char* dst = nullptr;
    XnStatus st = XnArena_Alloc(w->arena, len + 1, 16,
                                 reinterpret_cast<void**>(&dst));
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    int64_t off = 0;
    for (int32_t i = 0; (i < w->nTextSegs) && (off < len); ++i) {
        const XnNcTextSeg& seg = w->textSegs[i];
        int64_t n = seg.used;
        if (n > (len - off)) {
            n = len - off;
        }
        memcpy(dst + off, seg.data, static_cast<size_t>(n));
        off += n;
    }
    dst[len] = '\0';
    w->textView = dst;
    return XN_OK;
}

/// 确保块摘要存储能再放下 `need` 条记录（**分段链式**；段满才开新段）。
///
/// @param w   写出器。
/// @param need 需要的记录总数（累计口径）。
/// @return XN_OK / XN_OOM
/// @note **W219**：改前是"**一块连续数组 + 按 2 倍增长**"⇒ 每次扩容都要
///       **整份 `memcpy` 搬迁**⇒ ① 分配字节＝约 **2 倍**最终容量（倍增的
///       "历代和"，而 Arena **无单块释放** ⇒ 旧代**全部留存**）；② 每次扩容
///       都是一笔**大额**分配（⇒ 新开 Arena 块 ⇒ 分配次数与缺页双涨）；
///       ③ 搬迁＝反复**读旧写新**⇒ 缺页与带宽的大头。
///       改后：**段表 + 几何级数**（首段 `kInfoFirstSeg` 条、每段翻倍）⇒
///       ① **零搬迁**（段内连续、段满即开新段）；② 分配字节 ≈ **1.3 倍**所需
///       （而非 2 倍）；③ 段数 O(log 条数) ⇒ 段表**定长**（`kInfoMaxSegs`）。
/// @note **摘要条数与内容逐条不变**（变的只是**存放方式**）：`need` 仍按
///       **累计条数**判定 ⇒ 段表总容量恒 ≥ 已写块数；取出时按公共布局逐字段
///       展开 ⇒ 宿主看到的摘要**逐字节同款**。
/// @note **失败契约不变**：Arena 分配失败 ⇒ `XN_OOM`，且**一个字节都不写**
///       （既有输出逐字节不变，也不留"写了块却没摘要"的半截状态）。
XnStatus EnsureInfoCapacity(XnNcWriter* w, int64_t need) {
    if (need <= w->infoCapTotal) {
        return XN_OK;
    }
    if (w->nInfoSegs >= kInfoMaxSegs) {
        return XN_OOM;                  // 段表上界（几何级数 ⇒ 实际不可达）
    }
    // 新段容量＝**几何级数**：首段 `kInfoFirstSeg`，其后每段翻倍。
    const int64_t cap = (w->nInfoSegs == 0)
                      ? kInfoFirstSeg
                      : (w->infoSegs[w->nInfoSegs - 1].cap * 2);
    XnNcInfoRec* recs = nullptr;
    XnStatus st = XnArena_AllocArray(w->arena, cap,
                                     static_cast<int64_t>(sizeof(XnNcInfoRec)),
                                     reinterpret_cast<void**>(&recs));
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    XnNcInfoSeg& seg = w->infoSegs[w->nInfoSegs];
    seg.recs = recs;
    seg.count = 0;
    seg.cap = cap;
    ++w->nInfoSegs;
    w->infoCapTotal += cap;
    return XN_OK;
}

// ── 词法解析 ────────────────────────────────────────────────────────────

/// 判定字符是否空白。
/// @return 非 0 = 空白。
int32_t IsSpace(char c) {
    return (c == ' ') || (c == '\t') || (c == '\r');
}

/// 判定字符是否大写字母。
/// @return 非 0 = 字母。
int32_t IsAlpha(char c) {
    return (c >= 'A') && (c <= 'Z');
}

/// 判定字符是否数字。
/// @return 非 0 = 数字。
int32_t IsDigit(char c) {
    return (c >= '0') && (c <= '9');
}

/// 解析一行。
/// @param[out] out  接收解析结果。
/// @param[out] err  接收词法错误（无错误时 `errCode` 置 0）。
/// @return XN_OK / XN_POST_FAULT
XnStatus ParseLine(const char* text, int64_t bytes, int32_t lineNo,
                   XnNcLine* out, XnNcErr* err) {
    out->line = lineNo;
    out->blockNo = 0;
    out->nWords = 0;
    err->level = XN_NC_CHECK_OK;
    err->code = XN_NC_CHECK_CODE_OK;
    err->line = lineNo;
    err->blockNo = 0;
    err->col = 0;
    err->message = "";

    int64_t i = 0;
    // 行首的 N 块号
    while ((i < bytes) && IsSpace(text[i])) {
        ++i;
    }
    if ((i < bytes) && (text[i] == 'N')) {
        int64_t j = i + 1;
        int64_t v = 0;
        int32_t digits = 0;
        while ((j < bytes) && IsDigit(text[j])) {
            v = v * 10 + (text[j] - '0');
            ++digits;
            ++j;
        }
        if (digits > 0) {
            out->blockNo = static_cast<int32_t>(v);
            i = j;
        }
    }

    while (i < bytes) {
        while ((i < bytes) && IsSpace(text[i])) {
            ++i;
        }
        if (i >= bytes) {
            break;
        }
        char c = text[i];
        if (c == '(') {
            break;                      // ISO 注释：行尾全部忽略
        }
        if (c == ';') {
            break;                      // 分号注释：行尾全部忽略
        }
        if (!IsAlpha(c)) {
            err->level = XN_NC_CHECK_LEXICAL;
            err->code = XN_NC_CHECK_CODE_BAD_CHAR;
            err->col = static_cast<int32_t>(i + 1);
            err->blockNo = out->blockNo;
            err->message = "非法字符：NC 块只允许地址字母、数字、符号与空白";
            return XN_POST_FAULT;
        }
        if (out->nWords >= kMaxWords) {
            err->level = XN_NC_CHECK_LEXICAL;
            err->code = XN_NC_CHECK_CODE_BAD_WORD;
            err->col = static_cast<int32_t>(i + 1);
            err->blockNo = out->blockNo;
            err->message = "单块词数超限";
            return XN_POST_FAULT;
        }
        int64_t wordStart = i;
        ++i;
        // 数值部分（可缺省 → 裸字母判非法字）
        int32_t hasNum = 0;
        double value = 0.0;
        int32_t isCode = 0;
        if (i < bytes) {
            char n = text[i];
            int32_t sign = 1;
            if ((n == '-') || (n == '+')) {
                if (n == '-') {
                    sign = -1;
                }
                ++i;
                n = (i < bytes) ? text[i] : '\0';
            }
            if (IsDigit(n) || (n == '.')) {
                int32_t intDigits = 0;
                int32_t fracDigits = 0;
                int32_t seenDot = 0;
                double ip = 0.0;
                double fp = 0.0;
                while (i < bytes) {
                    char d = text[i];
                    if (IsDigit(d)) {
                        if (seenDot == 0) {
                            ip = ip * 10.0 + static_cast<double>(d - '0');
                            ++intDigits;
                        } else {
                            fp = fp * 10.0 + static_cast<double>(d - '0');
                            ++fracDigits;
                        }
                        ++i;
                    } else if ((d == '.') && (seenDot == 0)) {
                        seenDot = 1;
                        ++i;
                    } else {
                        break;
                    }
                }
                double scale = 1.0;
                for (int32_t k = 0; k < fracDigits; ++k) {
                    scale *= 10.0;
                }
                double v = (fracDigits > 0) ? (ip + fp / scale) : ip;
                if (intDigits == 0) {
                    err->level = XN_NC_CHECK_LEXICAL;
                    err->code = XN_NC_CHECK_CODE_BAD_NUMBER;
                    err->col = static_cast<int32_t>(wordStart + 1);
                    err->blockNo = out->blockNo;
                    err->message = "数值格式非法：缺少整数位";
                    return XN_POST_FAULT;
                }
                value = sign < 0 ? -v : v;
                hasNum = 1;
                isCode = ((c == 'G') || (c == 'M')) ? 1 : 0;
            }
        }
        if (hasNum == 0) {
            err->level = XN_NC_CHECK_LEXICAL;
            err->code = XN_NC_CHECK_CODE_BAD_WORD;
            err->col = static_cast<int32_t>(wordStart + 1);
            err->blockNo = out->blockNo;
            err->message = "非法地址字：字母后必须跟数值";
            return XN_POST_FAULT;
        }
        XnNcParsedWord* w = &out->words[out->nWords];
        w->letter = c;
        w->isCode = isCode;
        w->isNum = 1;
        w->value = value;
        w->col = static_cast<int32_t>(wordStart + 1);
        ++out->nWords;
    }
    return XN_OK;
}

/// 行区间（文本的一行）
struct XnNcLineSpan {
    int64_t begin;  ///< 行首偏移
    int64_t end;    ///< 行尾偏移（不含换行）
};

/// 取下一行。
/// @return 非 0 = 取到一行；0 = 已到文本末尾。
int32_t NextLine(const char* text, int64_t bytes, int64_t* pos,
                 XnNcLineSpan* span) {
    if (*pos >= bytes) {
        return 0;
    }
    span->begin = *pos;
    int64_t i = *pos;
    while ((i < bytes) && (text[i] != '\n')) {
        ++i;
    }
    span->end = i;
    *pos = (i < bytes) ? (i + 1) : bytes;
    return 1;
}

/// G/M 码合法集合（由方言表字面量抽取）
struct XnNcCodeSet {
    bool g[kCodeMax];  ///< G 码合法集（按码号索引）
    bool m[kCodeMax];  ///< M 码合法集（按码号索引）
};

/// 在一个字面量里抽取 "G<数字>" / "M<数字>" 码号。
void ScanCodesInText(const char* s, XnNcCodeSet* set) {
    if (s == nullptr) {
        return;
    }
    int32_t i = 0;
    while (s[i] != '\0') {
        char c = s[i];
        if ((c != 'G') && (c != 'M')) {
            ++i;
            continue;
        }
        int32_t j = i + 1;
        int32_t v = 0;
        int32_t digits = 0;
        while (IsDigit(s[j])) {
            v = v * 10 + (s[j] - '0');
            ++digits;
            ++j;
        }
        if (digits > 0) {
            if (v < kCodeMax) {
                if (c == 'G') {
                    set->g[v] = true;
                } else {
                    set->m[v] = true;
                }
            }
            i = j;
        } else {
            ++i;
        }
    }
}

/// 在一个字序模板里抽取码号。
/// @note **模板的终止标记是"字种类为 NONE 且无字面量文本"**——因为字面量项本身
///       的 `word` 也是 `XN_DIALECT_WORD_NONE`（`Dialect.h` 的字面量约定），故
///       不能只按 `word` 判终止。
void ScanCodesInTokens(const XnDialectToken* toks, XnNcCodeSet* set) {
    if (toks == nullptr) {
        return;
    }
    for (int32_t i = 0; sEnumRaw(toks[i].word) != XN_DIALECT_WORD_NONE ||
                        (toks[i].text != nullptr); ++i) {
        if (toks[i].text != nullptr) {
            ScanCodesInText(toks[i].text, set);
        }
    }
}

/// 从方言表收集合法的 G/M 码集合（**方言无关的判据来源**）。
void CollectCodes(const XnDialectTable* t, XnNcCodeSet* set) {
    memset(set, 0, sizeof(*set));
    if (t == nullptr) {
        return;
    }
    ScanCodesInText(t->modalRapid, set);
    ScanCodesInText(t->modalFeed, set);
    ScanCodesInText(t->arcCW, set);
    ScanCodesInText(t->arcCCW, set);
    ScanCodesInText(t->planeXY, set);
    ScanCodesInText(t->planeXZ, set);
    ScanCodesInText(t->planeYZ, set);
    ScanCodesInText(t->spindleFwd, set);
    ScanCodesInText(t->spindleRev, set);
    ScanCodesInText(t->spindleStop, set);
    ScanCodesInText(t->orient, set);
    ScanCodesInText(t->compLeft, set);
    ScanCodesInText(t->compRight, set);
    ScanCodesInText(t->compCancel, set);
    ScanCodesInText(t->progBegin, set);
    ScanCodesInText(t->progEnd, set);
    ScanCodesInText(t->subBegin, set);
    ScanCodesInText(t->subEnd, set);
    ScanCodesInText(t->safetyLine, set);
    ScanCodesInText(t->refPoint, set);
    ScanCodesInText(t->cycleCancel, set);
    // ── G54 族（工件坐标系选择）字面量（D-89 ④ / D-95）────────────────────
    //
    // **为什么必须扫**：本层（`XnNcCheck_Parse`）用方言表的字面量构造"该控制器
    // **合法**的 G/M 码集合"，再据此判定 NC 文本里的 G 码是否合法。
    // 而 `wcsWords` 是**写出层会真实写进程序**的 G54 族字面量（D-89 ④ 已落地
    // `wcsIndex` 的写出口）⇒ 不扫它 ⇒ **引擎自己写出的 `G54` 会被本层判成
    // "非法 G 码"** ⇒ **假阳性**（自检把自己的产物判为非法 ⇒ 宿主会拒绝
    // 一份完全正确的程序）。
    // ⇒ 漏扫的后果是**误报**，不是漏报；这比"漏掉一个非法码"更坏——
    // 它让自检在**正确产物上**失信。
    for (int32_t k = 0; k < 6; ++k) {
        ScanCodesInText(t->wcsWords[k], set);
    }
    ScanCodesInTokens(t->toolChangeWords, set);
    ScanCodesInTokens(t->subCallWords, set);
    ScanCodesInTokens(t->cycleDrillWords, set);
}

/// 判定地址字是否在 ISO 6983 允许集内。
/// @return 非 0 = 合法。
int32_t IsValidAddress(char c) {
    switch (c) {
        case 'A': case 'B': case 'C': case 'D': case 'F': case 'G':
        case 'H': case 'I': case 'J': case 'K': case 'L': case 'M':
        case 'N': case 'O': case 'P': case 'Q': case 'R': case 'S':
        case 'T': case 'U': case 'V': case 'W': case 'X': case 'Y':
        case 'Z':
            return 1;
        default:
            return 0;
    }
}

/// 渲染一个块到缓冲区（`buf` 可空 = 只算长度）。
/// @param[out] len 接收写入长度（不含 NUL）。
/// @param[out] wordCount 接收该块**实际写出**的词条数（可空 = 不要计数）。
/// @return XN_OK；数值不可表达时返回 `XN_POST_UNREPRESENTABLE`。
///
/// @note **长度与词条数**：`len` 恒为**逻辑长度**（与 `buf` 是否装得下**无关**——
///       装不下时只截断**写入**，计数照走）⇒ 调用方可据它一次性备好缓冲。
/// @note **词条计数口径**（W216：由本函数**顺带**给出，不再另走一趟遍历）：
///       **整块文本写出**（`text` 非空）⇒ 0（无 `XnNcWord` 参与渲染）；字面量词
///       （`isText` 非 0）**有文本**才计数；数值词**有地址字母**才计数
///       （`XN_DIALECT_WORD_NONE` 不渲染 ⇒ 不计数）。
/// @note **计数与渲染同源**：本函数**一边渲染一边计数** ⇒ 「摘要里报的词条数」与
///       「真正写进 NC 的词条数」**不可能**分叉（同一次遍历、同一套判据）。
XnStatus RenderBlockTo(char* buf, int64_t cap, const XnNcWriter* w,
                       const XnNcBlock* b, int32_t blockNo, int64_t* len,
                       int32_t* wordCount) {
    int64_t k = 0;
    int32_t nw = 0;                          // 实际写出的词条数（见文件头 @note）
    if (wordCount != nullptr) {
        *wordCount = 0;
    }
    if ((w->lineNo != 0) && (blockNo > 0)) {
        char tmp[24];
        int32_t n = WriteU64(tmp, static_cast<uint64_t>(blockNo));
        if (k < cap) { buf[k] = 'N'; }
        ++k;
        for (int32_t i = 0; i < n; ++i) {
            if (k < cap) { buf[k] = tmp[i]; }
            ++k;
        }
        if (k < cap) { buf[k] = ' '; }
        ++k;
    }
    if (b->text != nullptr) {
        int64_t n = b->textLen;
        if (n < 0) {
            n = 0;
        }
        for (int64_t i = 0; i < n; ++i) {
            if (k < cap) { buf[k] = b->text[i]; }
            ++k;
        }
    } else {
        for (int32_t i = 0; i < b->nWords; ++i) {
            const XnNcWord* wd = &b->words[i];
            if (i > 0) {
                if (k < cap) { buf[k] = ' '; }
                ++k;
            }
            if (wd->isText != 0) {
                const char* t = wd->text;
                if (t != nullptr) {
                    if (t[0] != '\0') {
                        ++nw;                  // 有文本 ⇒ 计入（与渲染同判据）
                    }
                    while (*t != '\0') {
                        if (k < cap) { buf[k] = *t; }
                        ++k;
                        ++t;
                    }
                }
                continue;
            }
            const char* L = AddressLetter(wd->kind);
            if (L[0] == '\0') {
                continue;                      // 无地址字的种类不渲染 ⇒ 不计数
            }
            ++nw;                              // 有地址字母 ⇒ 计入
            if (k < cap) { buf[k] = L[0]; }
            ++k;
            double v = wd->value;
            if ((w->metric == 0) &&
                ((IsLengthWord(wd->kind) != 0) ||
                 (sEnumRaw(wd->kind) == XN_DIALECT_WORD_F))) {
                v /= kUnitInch;
            }
            char tmp[32];
            int32_t n = FormatValue(tmp, 32, v, w->decimals,
                                    IsIntegralWord(wd->kind));
            if (n <= 0) {
                return XN_POST_UNREPRESENTABLE;
            }
            for (int32_t i2 = 0; i2 < n; ++i2) {
                if (k < cap) { buf[k] = tmp[i2]; }
                ++k;
            }
        }
    }
    *len = k;
    if (wordCount != nullptr) {
        *wordCount = nw;
    }
    return XN_OK;
}

/// 归一化时的模态状态
struct XnNcNormState {
    XnArcPlane plane;   ///< 当前平面模态
    XnMoveKind motion;  ///< 当前运动模态
    XnCompMode comp;    ///< 当前补偿状态
    int32_t    tool;    ///< 当前刀号
    double     feed;    ///< 当前进给
    double     rpm;     ///< 当前转速
    XnVec3     pos;     ///< 当前刀位（工件系 mm）
    int32_t    havePos; ///< 是否已有刀位
    int32_t    progNo;  ///< 程序号
    int32_t    seenProg;///< 是否已见到程序号
};

/// 取字序模板里的某个 M 码（用于识别换刀/子程序调用）。
/// @note 模板的终止标记是"字种类为 NONE 且无字面量文本"（见 `ScanCodesInTokens`）。
/// @return 码号；未找到返回 -1。
int32_t TemplateCode(const XnDialectToken* toks, char letter) {
    if (toks == nullptr) {
        return -1;
    }
    for (int32_t i = 0; sEnumRaw(toks[i].word) != XN_DIALECT_WORD_NONE ||
                        (toks[i].text != nullptr); ++i) {
        const char* t = toks[i].text;
        if ((t != nullptr) && (t[0] == letter) && IsDigit(t[1])) {
            int32_t v = 0;
            int32_t j = 1;
            while (IsDigit(t[j])) {
                v = v * 10 + (t[j] - '0');
                ++j;
            }
            return v;
        }
    }
    return -1;
}

/// 取一个字面量里的 M 码（用于识别子程序返回与程序结束）。
/// @return 码号；未找到返回 -1。
int32_t LiteralCode(const char* s, char letter) {
    if (s == nullptr) {
        return -1;
    }
    int32_t i = 0;
    while (s[i] != '\0') {
        if ((s[i] == letter) && IsDigit(s[i + 1])) {
            int32_t v = 0;
            int32_t j = i + 1;
            while (IsDigit(s[j])) {
                v = v * 10 + (s[j] - '0');
                ++j;
            }
            return v;
        }
        ++i;
    }
    return -1;
}

} // namespace

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// **前置声明**（W137）：块摘要要交出块的 `event`（`XnPostEvent`），而写出器在
// `Append` 里就要用它 ⇒ 本处（定义之前）须可见；**定义**见下方"G8 三层自检"节。
template <typename E>
int32_t sEnumRaw(const E& e);

// ── 写出器 ──────────────────────────────────────────────────────────────

extern "C" XnStatus XnNcWriter_Create(XnArena* arena, XnNcWriter** out) {
    if ((arena == nullptr) || (out == nullptr)) {
        return XN_BAD_PARAM;
    }
    XnNcWriter* w = nullptr;
    XnStatus st = XN_ARENA_NEW(arena, XnNcWriter, 1, &w);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    w->arena = arena;
    w->dialect = nullptr;
    w->decimals = xn_post_format::kMinDecimals;
    w->maxLen = 0;
    w->lineNo = 0;
    w->noStart = 1;
    w->noStep = 1;
    w->metric = 1;
    w->nTextSegs = 0;
    w->textCur = 0;
    w->textLen = 0;
    w->textView = nullptr;
    w->nBlocks = 0;
    w->nLines = 0;
    w->begun = 0;
    w->finished = 0;
    w->nInfoSegs = 0;
    w->infoCapTotal = 0;
    *out = w;
    return XN_OK;
}

extern "C" XnStatus XnNcWriter_DefaultOpts(XnNcWriterOpts* opts) {
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnNcWriterOpts));
    opts->metric = 1;
    opts->decimals = 0;
    opts->lineNumbers = 0;
    opts->maxLineLen = 0;
    opts->blockNoStart = 0;
    opts->blockNoStep = 0;
    opts->reserved0 = 0;
    opts->reserved1 = 0;
    opts->reserved2 = 0;
    return XN_OK;
}

extern "C" XnStatus XnNcWriter_Begin(XnNcWriter* w, const XnDialectTable* dialect,
                                     const XnNcWriterOpts* opts) {
    if ((w == nullptr) || (dialect == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (w->begun != 0) {
        return XN_BAD_PARAM;              // 重复 Begin 会丢弃已写内容
    }
    XnNcWriterOpts o;
    if (opts != nullptr) {
        if (opts->structSize != static_cast<int32_t>(sizeof(XnNcWriterOpts))) {
            return XN_BAD_PARAM;
        }
        o = *opts;
    } else {
        o.structSize = static_cast<int32_t>(sizeof(XnNcWriterOpts));
        o.metric = 1;
        o.decimals = 0;
        o.lineNumbers = 0;
        o.maxLineLen = 0;
        o.blockNoStart = 0;
        o.blockNoStep = 0;
        o.reserved0 = 0;
        o.reserved1 = 0;
        o.reserved2 = 0;
    }
    // 小数位：选项优先，其次方言默认；越界按"控制器表达不了"报不可表达。
    // ★ **W170**：算式与两道检查**改调共享实现**（`<Post/Format.h>` 的
    //   `xn_post_format::EffectiveDecimals`）⇒ 与判据侧（G2）**共用同一份**
    //   ⇒ 「写出的分辨率」与「比较用的分辨率」**不可能**分叉。
    int32_t dec = 0;
    const XnStatus decSt = xn_post_format::EffectiveDecimals(o.decimals, dialect, &dec);
    if (!XN_SUCCEEDED(decSt)) {
        return decSt;
    }
    w->dialect = dialect;
    w->decimals = dec;
    w->maxLen = (o.maxLineLen > 0) ? o.maxLineLen : dialect->maxLineLen;
    if (o.lineNumbers == 1) {
        w->lineNo = 1;
    } else if (o.lineNumbers == -1) {
        w->lineNo = 0;
    } else {
        w->lineNo = (dialect->needLineNumbers != 0) ? 1 : 0;
    }
    w->noStart = (o.blockNoStart > 0) ? o.blockNoStart
                : ((dialect->blockNoStart > 0) ? dialect->blockNoStart : 1);
    w->noStep = (o.blockNoStep > 0) ? o.blockNoStep
               : ((dialect->blockNoStep >= 1) ? dialect->blockNoStep : 1);
    w->metric = (o.metric != 0) ? 1 : 0;
    w->begun = 1;
    w->finished = 0;
    return XN_OK;
}

extern "C" XnStatus XnNcWriter_Append(XnNcWriter* w, const XnNcBlock* block,
                                       XnPostFault* fault) {
    if (fault != nullptr) {
        *fault = XN_POST_OK;
    }
    if ((w == nullptr) || (block == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (block->structSize != static_cast<int32_t>(sizeof(XnNcBlock))) {
        return XN_BAD_PARAM;
    }
    if ((w->begun == 0) || (w->finished != 0)) {
        return XN_BAD_PARAM;
    }
    /* ── **新增覆盖**（W138）：块的**字数组缺失** ⇒ **响亮失败**（不得崩）──────
     *
     * **缺陷（宿主可构造 ⇒ 可崩）**：`nWords > 0` 而 `words == nullptr` ⇒ 渲染层
     * （`RenderBlockTo` 的 `&b->words[i]`）**解引用空指针** ⇒ **段错误**。
     * （`text` 非空时该支路不被触及，但块的声明**自相矛盾**：声称有 `nWords` 个字
     * 却不提供字数组 ⇒ 静默当作零词同样是"自动修正"⇒ 程序与刀路不一致。）
     *
     * **错误码**：与本入口**既有的非法输入口径同款**——形参为 NULL / `structSize`
     * 不符一律 `XN_BAD_PARAM` ⇒ 本条**同款**（**不新造码**、**不改既有码的语义**；
     * D-102 ①：既有守卫的判据与错误码**一字不动** ⇒ 本条是**新增覆盖**）。
     * `*fault` 保持 `XN_POST_OK`（与既有的 `XN_BAD_PARAM` 路径同款：失败分类只
     * 承载"控制器表达不了"那一类）。
     *
     * **判据位置**：置于**任何落笔之前**（也在任何分配之前）⇒ 失败时**块数不增**、
     * **文本逐字节不变**、**摘要数组逐字节未改写**。 */
    if ((block->nWords > 0) && (block->words == nullptr)) {
        return XN_BAD_PARAM;
    }
    // **块摘要容量先备**（W137）：分配失败 ⇒ **一个字节都不写**（既有输出逐字节
    // 不变，也不留"写了块却没摘要"的半截状态）。
    XnStatus ist = EnsureInfoCapacity(w, static_cast<int64_t>(w->nBlocks) + 1);
    if (!XN_SUCCEEDED(ist)) {
        return ist;
    }
    int32_t blockNo = 0;
    if (w->lineNo != 0) {
        blockNo = (block->blockNo > 0) ? block->blockNo
                 : (w->noStart + w->noStep * w->nBlocks);
    }
    /* ── **单遍渲染**（W216）──────────────────────────────────────────────────
     *
     * **改前是"两遍"**：① `RenderBlockTo(nullptr, 0, …)` **只算长度**（不落笔）⇒
     * 每个数值词被**量化 + 格式化一次**（结果丢掉）；② 再 `RenderBlockTo(buf, …)`
     * **真渲染** ⇒ 同一个数值**再量化 + 再格式化一次**。
     * ⇒ 改前**每个数值词的格式化成本 ×2**，而渲染遍里的 `FormatValue` 是本层
     * **最贵的算术**（定点量化 + 十进制展开）。
     *
     * **改后是"一遍"**：直接渲染进**栈上小缓冲**；`RenderBlockTo` 的 `len` 恒为
     * **逻辑长度**（与缓冲装不装得下**无关**——装不下时只截断**写入**，计数照走）
     * ⇒ 一次渲染同时给出：① 逻辑长度；② **实际写出的词条数**（顺带计数 ⇒
     * 摘要里的 `wordCount` 与真正写进 NC 的词条数**同源、不会分叉**）。
     *
     * **语义逐条不变**（P6：NC 产出**逐字节相同**）：
     * ① **判据与错误码一字不动**：数值不可表达 ⇒ 仍是 `XN_POST_UNREPRESENTABLE`
     *    ＋ `fault = XN_POST_LIMIT`；超长 ⇒ 仍是 `XN_POST_UNREPRESENTABLE`（不折行、
     *    不截断）。
     * ② **检查顺序不动**：不可表达 ⇒ 超长 ⇒ 分配 ⇒ 落笔 ⇒ 记摘要（改后**分配**
     *    仍排在**超长检查之后** ⇒ "块太长 + Arena 耗尽"这组输入的返回码与改前
     *    **同款**：`XN_POST_UNREPRESENTABLE` 而不是 `XN_OOM`）。
     * ③ **Arena 分配尺寸不动**：仍是 `逻辑长度 + 1`、仍是 16 字节对齐、仍在
     *    "装不下栈缓冲"时才分配 ⇒ 分配次数与尺寸**与改前逐条同款**。
     * ④ **块摘要**：`wordCount` 改为**取渲染遍顺带给出的计数**（判据与改前的
     *    `CountRenderedWords` **逐条同款**：整块文本 ⇒ 0；字面量词**有文本**才
     *    计数；数值词**有地址字母**才计数）⇒ **摘要内容逐字节不变**。
     */
    char stackBuf[1024];
    char* buf = stackBuf;
    int64_t cap = 1024;
    char* arenaBuf = nullptr;
    int64_t written = 0;
    int32_t wordCount = 0;
    XnStatus st = RenderBlockTo(stackBuf, cap, w, block, blockNo, &written,
                                &wordCount);
    if (!XN_SUCCEEDED(st)) {
        if (fault != nullptr) {
            *fault = XN_POST_LIMIT;
        }
        return st;
    }
    if ((w->maxLen > 0) && (written > w->maxLen)) {
        if (fault != nullptr) {
            *fault = XN_POST_LIMIT;
        }
        return XN_POST_UNREPRESENTABLE;  // 不折行、不截断
    }
    // 块长超过栈缓冲 ⇒ 改走 Arena（**尺寸与改前逐字节同**：`逻辑长度 + 1`）。
    if (written + 1 > cap) {
        XnStatus as = XnArena_Alloc(w->arena, written + 1, 16,
                                    reinterpret_cast<void**>(&arenaBuf));
        if (!XN_SUCCEEDED(as)) {
            return as;
        }
        buf = arenaBuf;
        cap = written + 1;
        int64_t written2 = 0;
        int32_t wordCount2 = 0;
        st = RenderBlockTo(buf, cap, w, block, blockNo, &written2, &wordCount2);
        if (!XN_SUCCEEDED(st)) {
            if (fault != nullptr) {
                *fault = XN_POST_LIMIT;
            }
            return st;
        }
        written = written2;
        wordCount = wordCount2;
    }
    st = BufferAppend(w, buf, written);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    st = BufferAppend(w, "\n", 1);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    ++w->nBlocks;
    ++w->nLines;
    // **块元数据只读出**（W137）：记录摘要（**不改写**块的 `event` / `flags`，
    // 也不参与渲染 ⇒ NC 产出逐字节不变）。**W219**：改存**紧凑记录**（12 字节）
    // ⇒ `structSize` 与 `blockNo` **不入存**（前者是常量、后者是块流内的位置
    // ⇒ 取出时按公共布局**算出来** ⇒ 值逐条同款）。
    XnNcInfoSeg& seg = w->infoSegs[w->nInfoSegs - 1];
    XnNcInfoRec* rec = &seg.recs[seg.count];
    rec->event = sEnumRaw(block->event);                // 按位取值（越界值不触发 UB）
    rec->flags = static_cast<int32_t>(block->flags);
    rec->wordCount = wordCount;                         // 渲染遍顺带计数（同源、不分叉）
    ++seg.count;
    return XN_OK;
}

extern "C" XnStatus XnNcWriter_Finish(XnNcWriter* w, XnNcText* out) {
    if ((w == nullptr) || (out == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnNcText))) {
        return XN_BAD_PARAM;
    }
    if ((w->begun == 0) || (w->finished != 0)) {
        return XN_BAD_PARAM;
    }
    XnStatus st = MaterializeText(w);
    if (!XN_SUCCEEDED(st)) {
        return st;                        // 失败不改写 *out（既有失败契约）
    }
    out->nBlocks = w->nBlocks;
    out->nLines = w->nLines;
    out->reserved0 = 0;
    out->bytes = w->textLen;
    out->text = w->textView;
    w->finished = 1;
    return XN_OK;
}

extern "C" XnStatus XnNcWriter_BlockInfo(const XnNcWriter* w, XnNcBlockInfo* out,
                                          int32_t cap, int32_t* nOut) {
    if ((w == nullptr) || (nOut == nullptr) || (cap < 0)) {
        return XN_BAD_PARAM;
    }
    if ((out == nullptr) && (cap > 0)) {
        return XN_BAD_PARAM;
    }
    if (w->begun == 0) {
        return XN_BAD_PARAM;                    // 尚未 Begin（与同层其余入口同口径）
    }
    const int32_t n = w->nBlocks;
    if (n > cap) {
        *nOut = n;                              // 两段式失败契约：写出需求数
        return XN_OVERFLOW;                     // 摘要数组逐字节未改写（**不截断**）
    }
    // **逐元素校版本头**（预检遍；**任何落笔之前** ⇒ 失败时数组逐字节未改写）。
    for (int32_t i = 0; i < n; ++i) {
        const int32_t ss = out[i].structSize;
        if ((ss != 0) && (ss != static_cast<int32_t>(sizeof(XnNcBlockInfo)))) {
            return XN_BAD_PARAM;                // 旧布局 ⇒ 拒（不越界写）
        }
    }
    /* ── **逐段展开**（W219）──────────────────────────────────────────────────
     *
     * **改前**是一块连续数组 ⇒ `out[i] = w->infos[i]`（整条结构体拷贝）。
     * **改后**是**分段链式**存储 ⇒ 逐段走一遍，按**公共布局**逐字段写进
     * **调用方预分配**的 `out` ⇒ **零额外分配**（不在此处物化中间数组）。
     *
     * **内容逐条逐字节同款**：`structSize` 恒为 `sizeof(XnNcBlockInfo)`
     * （改前是**存进去的**常量，改后是**算出来的**常量 ⇒ 同值）；`blockNo`
     * 恒为**块流内的 0 起连续序号**（改前存的是写入时的下标，改后算的是
     * 展开时的序号 ⇒ 同值）；`event` / `flags` / `wordCount` 逐条照抄。 */
    int32_t k = 0;
    for (int32_t s = 0; s < w->nInfoSegs; ++s) {
        const XnNcInfoSeg& seg = w->infoSegs[s];
        for (int64_t j = 0; j < seg.count; ++j) {
            out[k].structSize = static_cast<int32_t>(sizeof(XnNcBlockInfo));
            out[k].blockNo = k;                          // 块流内的 0 起连续序号
            out[k].event = seg.recs[j].event;
            out[k].flags = seg.recs[j].flags;
            out[k].wordCount = seg.recs[j].wordCount;
            ++k;
        }
    }
    *nOut = n;
    return XN_OK;
}

// ── G8 三层自检 ─────────────────────────────────────────────────────────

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

extern "C" XnStatus XnNcCheck_Parse(const char* text, int64_t bytes,
                                    const XnDialectTable* dialect,
                                    XnNcCheckLevel depth,
                                    XnNcCheckReport* rep) {
    if ((text == nullptr) || (rep == nullptr) || (dialect == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (rep->structSize != static_cast<int32_t>(sizeof(XnNcCheckReport))) {
        return XN_BAD_PARAM;
    }
    if (bytes < 0) {
        return XN_BAD_PARAM;
    }
    rep->level = XN_NC_CHECK_OK;
    rep->code = XN_NC_CHECK_CODE_OK;
    rep->line = 0;
    rep->blockNo = 0;
    rep->col = 0;
    rep->message = "自检通过";

    XnNcCodeSet codes;
    CollectCodes(dialect, &codes);

    // ── 词法层 ───────────────────────────────────────────────────────────
    int64_t pos = 0;
    int32_t lineNo = 0;
    XnNcLine ln;
    XnNcErr err;
    XnNcLineSpan span;
    while (NextLine(text, bytes, &pos, &span)) {
        ++lineNo;
        int64_t lineLen = span.end - span.begin;
        if ((dialect->maxLineLen > 0) && (lineLen > dialect->maxLineLen)) {
            rep->level = XN_NC_CHECK_LEXICAL;
            rep->code = XN_NC_CHECK_CODE_LINE_TOO_LONG;
            rep->line = lineNo;
            rep->col = static_cast<int32_t>(dialect->maxLineLen + 1);
            rep->message = "单行超长：控制器的行长上限由方言表给定";
            return XN_POST_FAULT;
        }
        XnStatus ps = ParseLine(text + span.begin, lineLen, lineNo, &ln, &err);
        if (!XN_SUCCEEDED(ps)) {
            rep->level = err.level;
            rep->code = err.code;
            rep->line = err.line;
            rep->blockNo = err.blockNo;
            rep->col = err.col;
            rep->message = err.message;
            return XN_POST_FAULT;
        }
        if (ln.nWords == 0) {
            continue;                       // 空行不是块
        }
        for (int32_t i = 0; i < ln.nWords; ++i) {
            const XnNcParsedWord* w = &ln.words[i];
            if (!IsValidAddress(w->letter)) {
                rep->level = XN_NC_CHECK_LEXICAL;
                rep->code = XN_NC_CHECK_CODE_BAD_WORD;
                rep->line = lineNo;
                rep->blockNo = ln.blockNo;
                rep->col = w->col;
                rep->message = "非法地址字：不在 ISO 6983 地址集内";
                return XN_POST_FAULT;
            }
            if (w->isCode != 0) {
                int32_t code = static_cast<int32_t>(w->value);
                if ((code < 0) || (code >= kCodeMax)) {
                    rep->level = XN_NC_CHECK_LEXICAL;
                    rep->code = (w->letter == 'G') ? XN_NC_CHECK_CODE_BAD_GCODE
                                                  : XN_NC_CHECK_CODE_BAD_MCODE;
                    rep->line = lineNo;
                    rep->blockNo = ln.blockNo;
                    rep->col = w->col;
                    rep->message = "G/M 码越界";
                    return XN_POST_FAULT;
                }
                bool ok = (w->letter == 'G') ? codes.g[code] : codes.m[code];
                if (!ok) {
                    rep->level = XN_NC_CHECK_SYNTAX;
                    rep->code = (w->letter == 'G') ? XN_NC_CHECK_CODE_BAD_GCODE
                                                  : XN_NC_CHECK_CODE_BAD_MCODE;
                    rep->line = lineNo;
                    rep->blockNo = ln.blockNo;
                    rep->col = w->col;
                    rep->message = (w->letter == 'G')
                        ? "非法 G 码：不在方言表声明的命令字面量集合内"
                        : "非法 M 码：不在方言表声明的命令字面量集合内";
                    return XN_POST_FAULT;
                }
            }
        }
    }
    if (sEnumRaw(depth) < XN_NC_CHECK_SYNTAX) {     // **按位取值**（不读枚举值）
        return XN_OK;
    }

    // ── 语法层：模态闭合 / 循环配对 / 子程序配对 / 空块 ───────────────────
    int32_t toolChgCode = TemplateCode(dialect->toolChangeWords, 'M');
    int32_t subCallCode = TemplateCode(dialect->subCallWords, 'M');
    int32_t subEndCode = LiteralCode(dialect->subEnd, 'M');
    int32_t compActive = 0;        // 0 = 无补偿；1 = 左；2 = 右
    int32_t cycleActive = 0;       // 固定循环是否在模态体系内
    int32_t subDepth = 0;          // 子程序嵌套深度
    int32_t progSeen = 0;          // 是否已见程序号
    int32_t progNo = 0;            // 程序号
    pos = 0;
    lineNo = 0;
    while (NextLine(text, bytes, &pos, &span)) {
        ++lineNo;
        XnStatus ps = ParseLine(text + span.begin, span.end - span.begin,
                                lineNo, &ln, &err);
        if (!XN_SUCCEEDED(ps)) {
            return XN_POST_FAULT;    // 词法层已拦下，这里不会到
        }
        if (ln.nWords == 0) {
            continue;
        }
        int32_t hasInstr = 0;
        int32_t isProgNo = 0;
        for (int32_t i = 0; i < ln.nWords; ++i) {
            const XnNcParsedWord* w = &ln.words[i];
            if (w->letter == 'N') {
                continue;               // 块号不是指令
            }
            hasInstr = 1;
            if ((w->letter == 'O') && (w->isCode == 0)) {
                if (progSeen == 0) {
                    progSeen = 1;
                    progNo = static_cast<int32_t>(w->value);
                    isProgNo = 1;
                } else {
                    ++subDepth;         // 子程序定义
                }
                continue;
            }
            if (w->isCode == 0) {
                continue;
            }
            int32_t code = static_cast<int32_t>(w->value);
            if (w->letter == 'G') {
                if (code == 40) { compActive = 0; }
                else if (code == 41) { compActive = 1; }
                else if (code == 42) { compActive = 2; }
                else if (code == 80) { cycleActive = 0; }
                else if ((code >= 81) && (code <= 89)) { cycleActive = 1; }
            } else {
                if ((code == subEndCode) && (subEndCode >= 0)) {
                    if (subDepth <= 0) {
                        rep->level = XN_NC_CHECK_SEMANTIC;
                        rep->code = XN_NC_CHECK_CODE_SUB_UNPAIRED;
                        rep->line = lineNo;
                        rep->blockNo = ln.blockNo;
                        rep->col = w->col;
                        rep->message = "子程序返回多出：没有对应的子程序入口";
                        return XN_POST_FAULT;
                    }
                    --subDepth;
                } else if ((code == subCallCode) && (subCallCode >= 0)) {
                    // 子程序调用：不是定义，不改深度
                } else if ((code == toolChgCode) && (toolChgCode >= 0)) {
                    // 换刀：指令存在
                }
            }
        }
        if (hasInstr == 0) {
            rep->level = XN_NC_CHECK_SYNTAX;
            rep->code = XN_NC_CHECK_CODE_EMPTY_BLOCK;
            rep->line = lineNo;
            rep->blockNo = ln.blockNo;
            rep->col = 1;
            rep->message = "空块：只有块号而无任何指令";
            return XN_POST_FAULT;
        }
        (void)isProgNo;
        (void)progNo;
    }
    if (compActive != 0) {
        rep->level = XN_NC_CHECK_SEMANTIC;
        rep->code = XN_NC_CHECK_CODE_MODAL_OPEN;
        rep->line = lineNo;
        rep->blockNo = 0;
        rep->col = 0;
        rep->message = "模态未闭合：补偿已进入但程序结束前未取消";
        return XN_POST_FAULT;
    }
    if (cycleActive != 0) {
        rep->level = XN_NC_CHECK_SEMANTIC;
        rep->code = XN_NC_CHECK_CODE_CYCLE_UNPAIRED;
        rep->line = lineNo;
        rep->blockNo = 0;
        rep->col = 0;
        rep->message = "固定循环未闭合：循环已进入但程序结束前未取消";
        return XN_POST_FAULT;
    }
    if (subDepth != 0) {
        rep->level = XN_NC_CHECK_SEMANTIC;
        rep->code = XN_NC_CHECK_CODE_SUB_UNPAIRED;
        rep->line = lineNo;
        rep->blockNo = 0;
        rep->col = 0;
        rep->message = "子程序未闭合：子程序入口数与返回数不等";
        return XN_POST_FAULT;
    }
    if (sEnumRaw(depth) < XN_NC_CHECK_SEMANTIC) {   // **按位取值**（不读枚举值）
        return XN_OK;
    }

    // ── 语义层：圆弧自洽（I/J/K 与 R 互斥）与几何完整性 ───────────────────
    XnNcNormState st;
    memset(&st, 0, sizeof(st));
    st.plane = XN_ARC_XY;
    st.motion = XN_MOVE_RAPID;
    st.comp = XN_COMP_OFF;
    pos = 0;
    lineNo = 0;
    while (NextLine(text, bytes, &pos, &span)) {
        ++lineNo;
        XnStatus ps = ParseLine(text + span.begin, span.end - span.begin,
                                lineNo, &ln, &err);
        if (!XN_SUCCEEDED(ps)) {
            return XN_POST_FAULT;
        }
        if (ln.nWords == 0) {
            continue;
        }
        int32_t motionCode = -1;
        int32_t nInstr = 0;
        int32_t hasI = 0, hasJ = 0, hasK = 0, hasR = 0;
        double vi = 0.0, vj = 0.0, vk = 0.0, vr = 0.0;
        int32_t hasCoord = 0;
        double ex = st.pos.x, ey = st.pos.y, ez = st.pos.z;
        for (int32_t i = 0; i < ln.nWords; ++i) {
            const XnNcParsedWord* w = &ln.words[i];
            if (w->letter == 'N') {
                continue;                   // 块号不是指令
            }
            ++nInstr;
            if (w->isCode != 0) {
                int32_t code = static_cast<int32_t>(w->value);
                if (w->letter == 'G') {
                    if ((code >= 0) && (code <= 3)) {
                        motionCode = code;
                    }
                    if ((code >= 17) && (code <= 19)) {
                        if (code == 17) { st.plane = XN_ARC_XY; }
                        else if (code == 18) { st.plane = XN_ARC_XZ; }
                        else { st.plane = XN_ARC_YZ; }
                    }
                }
                continue;
            }
            switch (w->letter) {
                case 'X': ex = w->value; hasCoord = 1; break;
                case 'Y': ey = w->value; hasCoord = 1; break;
                case 'Z': ez = w->value; hasCoord = 1; break;
                case 'I': vi = w->value; hasI = 1; break;
                case 'J': vj = w->value; hasJ = 1; break;
                case 'K': vk = w->value; hasK = 1; break;
                case 'R': vr = w->value; hasR = 1; break;
                default: break;
            }
        }
        int32_t isArc = ((motionCode == 2) || (motionCode == 3)) ? 1 : 0;
        if (isArc != 0) {
            if ((hasI + hasJ + hasK) > 0) {
                if (hasR != 0) {
                    rep->level = XN_NC_CHECK_SEMANTIC;
                    rep->code = XN_NC_CHECK_CODE_ARC_IJK;
                    rep->line = lineNo;
                    rep->blockNo = ln.blockNo;
                    rep->col = 1;
                    rep->message = "圆弧块同时含 I/J/K 与 R：二者互斥，"
                                   "同现会让圆弧定义不唯一";
                    return XN_POST_FAULT;
                }
                // 圆心 = 起点 + 偏移（平面决定轴向）
                double cx = st.pos.x, cy = st.pos.y, cz = st.pos.z;
                if (st.plane == XN_ARC_XY) {
                    cx += vi; cy += vj; cz += vk;
                } else if (st.plane == XN_ARC_XZ) {
                    cx += vi; cz += vj; cy += vk;
                } else {
                    cy += vi; cz += vj; cx += vk;
                }
                double r1 = dist3(st.pos.x - cx, st.pos.y - cy, st.pos.z - cz);
                double r2 = dist3(ex - cx, ey - cy, ez - cz);
                if (fabs(r1 - r2) > kGeomTol) {
                    rep->level = XN_NC_CHECK_SEMANTIC;
                    rep->code = XN_NC_CHECK_CODE_ARC_IJK;
                    rep->line = lineNo;
                    rep->blockNo = ln.blockNo;
                    rep->col = 1;
                    rep->message = "圆弧不自洽：I/J/K 给出的圆心到起点与终点的"
                                   "距离不相等";
                    return XN_POST_FAULT;
                }
            } else if (hasR == 0) {
                rep->level = XN_NC_CHECK_SEMANTIC;
                rep->code = XN_NC_CHECK_CODE_ARC_IJK;
                rep->line = lineNo;
                rep->blockNo = ln.blockNo;
                rep->col = 1;
                rep->message = "圆弧块既无 I/J/K 也无 R：圆弧不可表达";
                return XN_POST_FAULT;
            } else {
                double r = fabs(vr);
                double chord = dist3(ex - st.pos.x, ey - st.pos.y, ez - st.pos.z);
                if ((r <= 0.0) || (chord > 2.0 * r + kGeomTol)) {
                    rep->level = XN_NC_CHECK_SEMANTIC;
                    rep->code = XN_NC_CHECK_CODE_ARC_IJK;
                    rep->line = lineNo;
                    rep->blockNo = ln.blockNo;
                    rep->col = 1;
                    rep->message = "圆弧不自洽：R 半径无法覆盖起终点弦长";
                    return XN_POST_FAULT;
                }
            }
        } else if ((motionCode >= 0) && (hasCoord == 0) &&
                   (motionCode <= 1) && (nInstr == 1)) {
            rep->level = XN_NC_CHECK_SEMANTIC;
            rep->code = XN_NC_CHECK_CODE_NO_GEOMETRY;
            rep->line = lineNo;
            rep->blockNo = ln.blockNo;
            rep->col = 1;
            rep->message = "几何块缺终点字：运动块只含运动字而未给出任何坐标";
            return XN_POST_FAULT;
        }
        if (hasCoord != 0) {
            st.pos.x = ex;
            st.pos.y = ey;
            st.pos.z = ez;
            st.havePos = 1;
        }
    }
    return XN_OK;
}

// ── 归一化与等价性比对 ─────────────────────────────────────────────────
extern "C" XnStatus XnNcNormalize(XnArena* arena, const char* text, int64_t bytes,
                                   const XnDialectTable* dialect,
                                   XnNcNorm* out) {
    if ((arena == nullptr) || (text == nullptr) || (dialect == nullptr) ||
        (out == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnNcNorm))) {
        return XN_BAD_PARAM;
    }
    if (bytes < 0) {
        return XN_BAD_PARAM;
    }
    // 先数块（两遍扫描：先数后分配，避免无界增长的临时缓冲）
    int32_t nBlocks = 0;
    int64_t pos = 0;
    XnNcLineSpan span;
    XnNcLine ln;
    XnNcErr err;
    while (NextLine(text, bytes, &pos, &span)) {
        XnStatus ps = ParseLine(text + span.begin, span.end - span.begin, 1,
                                &ln, &err);
        if (!XN_SUCCEEDED(ps)) {
            return XN_POST_FAULT;
        }
        // **产出端守卫**（D-94 第三类，本批 W98 补）：词法层的数字累积**无位数上限**
        // ⇒ 数百位的数字把 `double` 累成 `±Inf` ⇒ 归一算子的浮点承载（`end` /
        // `center` / `radius` / `feed` / `rpm`）会带非有限值 ⇒ **只报错、绝不修正**
        // （`XN_BAD_PARAM`：参数值非法 ⇒ D-102 ① 的新增拒绝口径）。
        // **位置**：本遍是**数块遍**（文本本来就要解析两遍）⇒ 守卫落在
        // **任何分配（`XN_ARENA_NEW`）与任何落笔（`ops[nOps] = op`）之前**
        // ⇒ 失败时 `*out`（`nOps` / `ops`）**逐字节未改写**。
        if (!sNormWordsFinite(ln)) {
            return XN_BAD_PARAM;
        }
        if (ln.nWords > 0) {
            ++nBlocks;
        }
    }
    XnNcOp* ops = nullptr;
    if (nBlocks > 0) {
        XnStatus as = XN_ARENA_NEW(arena, XnNcOp, nBlocks, &ops);
        if (!XN_SUCCEEDED(as)) {
            return as;
        }
    }
    XnNcNormState st;
    memset(&st, 0, sizeof(st));
    st.plane = XN_ARC_XY;
    st.motion = XN_MOVE_RAPID;
    st.comp = XN_COMP_OFF;
    int32_t toolChgCode = TemplateCode(dialect->toolChangeWords, 'M');
    int32_t subCallCode = TemplateCode(dialect->subCallWords, 'M');
    int32_t subEndCode = LiteralCode(dialect->subEnd, 'M');
    int32_t progEndCode = LiteralCode(dialect->progEnd, 'M');
    int32_t nOps = 0;
    pos = 0;
    int32_t lineNo = 0;
    while (NextLine(text, bytes, &pos, &span)) {
        ++lineNo;
        XnStatus ps = ParseLine(text + span.begin, span.end - span.begin,
                                lineNo, &ln, &err);
        if (!XN_SUCCEEDED(ps)) {
            return XN_POST_FAULT;
        }
        if (ln.nWords == 0) {
            continue;
        }
        XnNcOp op;
        memset(&op, 0, sizeof(op));
        op.structSize = static_cast<int32_t>(sizeof(XnNcOp));
        op.line = lineNo;
        op.kind = XN_NC_OP_MOTION;
        int32_t motionCode = -1;
        int32_t hasI = 0, hasJ = 0, hasK = 0, hasR = 0;
        double vi = 0.0, vj = 0.0, vk = 0.0, vr = 0.0;
        int32_t hasCoord = 0;
        double ex = st.pos.x, ey = st.pos.y, ez = st.pos.z;
        int32_t isProgNo = 0;
        for (int32_t i = 0; i < ln.nWords; ++i) {
            const XnNcParsedWord* w = &ln.words[i];
            if (w->letter == 'N') {
                continue;
            }
            if ((w->letter == 'O') && (w->isCode == 0)) {
                if (st.seenProg == 0) {
                    st.seenProg = 1;
                    st.progNo = static_cast<int32_t>(w->value);
                    isProgNo = 1;
                } else {
                    op.kind = XN_NC_OP_SUB_BEGIN;
                }
                continue;
            }
            if (w->isCode != 0) {
                int32_t code = static_cast<int32_t>(w->value);
                if (w->letter == 'G') {
                    if ((code >= 0) && (code <= 3)) {
                        motionCode = code;
                    }
                    if ((code >= 17) && (code <= 19)) {
                        if (code == 17) { st.plane = XN_ARC_XY; }
                        else if (code == 18) { st.plane = XN_ARC_XZ; }
                        else { st.plane = XN_ARC_YZ; }
                    }
                    if (code == 4) {
                        op.kind = XN_NC_OP_DWELL;
                    }
                    if ((code >= 81) && (code <= 89)) {
                        op.kind = XN_NC_OP_CYCLE;
                    }
                    if (code == 40) { st.comp = XN_COMP_OFF; }
                    else if (code == 41) { st.comp = XN_COMP_LEFT; }
                    else if (code == 42) { st.comp = XN_COMP_RIGHT; }
                } else {
                    if ((code == toolChgCode) && (toolChgCode >= 0)) {
                        op.kind = XN_NC_OP_TOOL_CHG;
                    }
                    if ((code == subEndCode) && (subEndCode >= 0)) {
                        op.kind = XN_NC_OP_SUB_END;
                    }
                    if ((code == progEndCode) && (progEndCode >= 0)) {
                        op.kind = XN_NC_OP_PROG_END;
                    }
                    if ((code == subCallCode) && (subCallCode >= 0)) {
                        op.kind = XN_NC_OP_SUB_BEGIN;
                    }
                }
                continue;
            }
            switch (w->letter) {
                case 'X': ex = w->value; hasCoord = 1; break;
                case 'Y': ey = w->value; hasCoord = 1; break;
                case 'Z': ez = w->value; hasCoord = 1; break;
                case 'I': vi = w->value; hasI = 1; break;
                case 'J': vj = w->value; hasJ = 1; break;
                case 'K': vk = w->value; hasK = 1; break;
                case 'R': vr = w->value; hasR = 1; break;
                case 'F': st.feed = w->value; break;
                case 'S': st.rpm = w->value; break;
                case 'T': st.tool = static_cast<int32_t>(w->value); break;
                default: break;
            }
        }
        if (isProgNo != 0) {
            op.kind = XN_NC_OP_PROG_BEGIN;
        }
        op.plane = st.plane;
        op.comp = st.comp;
        op.tool = st.tool;
        op.feed = st.feed;
        op.rpm = st.rpm;
        if (motionCode == 0) {
            st.motion = XN_MOVE_RAPID;
        } else if (motionCode == 1) {
            st.motion = XN_MOVE_FEED;
        } else if ((motionCode == 2) || (motionCode == 3)) {
            st.motion = XN_MOVE_ARC;
        }
        op.motion = st.motion;
        if (op.kind == XN_NC_OP_MOTION) {
            if (hasCoord != 0) {
                op.end.x = ex;
                op.end.y = ey;
                op.end.z = ez;
            } else {
                op.end = st.pos;
            }
            if ((motionCode == 2) || (motionCode == 3)) {
                if ((hasI + hasJ + hasK) > 0) {
                    double cx = st.pos.x, cy = st.pos.y, cz = st.pos.z;
                    if (st.plane == XN_ARC_XY) {
                        cx += vi; cy += vj; cz += vk;
                    } else if (st.plane == XN_ARC_XZ) {
                        cx += vi; cz += vj; cy += vk;
                    } else {
                        cy += vi; cz += vj; cx += vk;
                    }
                    op.center.x = cx;
                    op.center.y = cy;
                    op.center.z = cz;
                    op.radius = dist3(st.pos.x - cx, st.pos.y - cy, st.pos.z - cz);
                    op.arcFull = (dist3(op.end.x - st.pos.x, op.end.y - st.pos.y,
                                        op.end.z - st.pos.z) <= kGeomTol) ? 1 : 0;
                } else {
                    op.radius = (hasR != 0) ? fabs(vr) : 0.0;
                }
            }
            st.pos = op.end;
            st.havePos = 1;
        }
        ops[nOps] = op;
        ++nOps;
    }
    out->nOps = nOps;
    out->reserved0 = 0;
    out->reserved1 = 0;
    out->ops = ops;
    return XN_OK;
}

extern "C" XnStatus XnNcCompare(const XnNcNorm* a, const XnNcNorm* b,
                                XnNcCompareResult* out) {
    if ((a == nullptr) || (b == nullptr) || (out == nullptr)) {
        return XN_BAD_PARAM;
    }
    if ((a->structSize != static_cast<int32_t>(sizeof(XnNcNorm))) ||
        (b->structSize != static_cast<int32_t>(sizeof(XnNcNorm))) ||
        (out->structSize != static_cast<int32_t>(sizeof(XnNcCompareResult)))) {
        return XN_BAD_PARAM;
    }
    XnNcCompareResult r;
    memset(&r, 0, sizeof(r));
    r.structSize = static_cast<int32_t>(sizeof(XnNcCompareResult));
    r.nOpsA = a->nOps;
    r.nOpsB = b->nOps;
    r.firstDiff = -1;
    int32_t n = (a->nOps < b->nOps) ? a->nOps : b->nOps;
    // **算子的浮点承载一律须有限（D-94 第三类，本批 W88 补齐；族级审计）**：
    // `XnNcOp` 的八个 double 经 `XnNcNorm.ops` 的**指针数组**间接到达本入口 ⇒
    // 门禁**静态不可逐字段枚举** ⇒ 按**族级**登记（理由是强制字段）。
    // **要害**：本入口的判据是 `fabs(a - b) > kEps`，而 **NaN 与任何值的比较恒为
    // false** ⇒ NaN 算子**穿过**判据 ⇒ **差异被静默漏报** ⇒ 两个**不同**的程序
    // 被判"逐算子等价"⇒ **G8 语义等价门禁被架空** ⇒ 模态压缩的真缺陷可以蒙混
    // 过关 ⇒ **程序与刀路不一致 ⇒ 过切**（D-98：漏报 = 过切）。
    // 另有**产出端**的溢出路径：词法层的数字累积无位数上限 ⇒ 数百位的数字把
    // `double` 累成 `+Inf` ⇒ `Inf - Inf` 得 NaN ⇒ 圆心/半径也会变 NaN（本批在
    // **消费端**兜住；产出端的位数上限已登记为待裁项）。
    // **只报错、绝不修正**（不夹 0、不换缺省 ⇒ 自动修正，`00 篇` §3.3 禁）；
    // 失败路径**不改写** `*out`（守卫在 `*out = r;` **之前** ⇒ 出参哨兵原样还在）。
    if ((n > 0) && ((a->ops == nullptr) || (b->ops == nullptr))) {
        return XN_BAD_PARAM;          // 算子数非零却无算子数组（自相矛盾）
    }
    for (int32_t i = 0; i < n; ++i) {
        if (!OpFinite(a->ops[i]) || !OpFinite(b->ops[i])) {
            return XN_BAD_PARAM;
        }
    }
    for (int32_t i = 0; i < n; ++i) {
        const XnNcOp* oa = &a->ops[i];
        const XnNcOp* ob = &b->ops[i];
        XnNcDiffKind kind = XN_NC_DIFF_NONE;
        /* **按位取值**（D-109 ③ / D-118 ①）：`a` / `b` 是**调用方给的**
           `XnNcNorm` ⇒ `ops[]` 里的枚举字段是**引擎外**的值 ⇒ **读越界的枚举
           对象本身即 UB** ⇒ 比对判据自身成了缺陷。形参取 const 引用 ⇒ 调用点
           不触发 lvalue-to-rvalue 转换。判据与错误码**一字不动**（D-102 ①）。*/
        const int32_t oaKindRaw = sEnumRaw(oa->kind);
        const int32_t obKindRaw = sEnumRaw(ob->kind);
        const int32_t oaMotionRaw = sEnumRaw(oa->motion);
        const int32_t obMotionRaw = sEnumRaw(ob->motion);
        const int32_t oaPlaneRaw = sEnumRaw(oa->plane);
        const int32_t obPlaneRaw = sEnumRaw(ob->plane);
        const int32_t oaCompRaw = sEnumRaw(oa->comp);
        const int32_t obCompRaw = sEnumRaw(ob->comp);
        if (oaKindRaw != obKindRaw) {
            kind = XN_NC_DIFF_KIND;
        } else if ((oa->tool != ob->tool)) {
            kind = XN_NC_DIFF_TOOL;
        } else if ((oaMotionRaw != obMotionRaw) || (oaPlaneRaw != obPlaneRaw) ||
                   (oaCompRaw != obCompRaw) ||
                   (fabs(oa->feed - ob->feed) > kEps) ||
                   (fabs(oa->rpm - ob->rpm) > kEps)) {
            kind = XN_NC_DIFF_MODAL;
        } else if ((fabs(oa->end.x - ob->end.x) > kEps) ||
                   (fabs(oa->end.y - ob->end.y) > kEps) ||
                   (fabs(oa->end.z - ob->end.z) > kEps) ||
                   (fabs(oa->center.x - ob->center.x) > kEps) ||
                   (fabs(oa->center.y - ob->center.y) > kEps) ||
                   (fabs(oa->center.z - ob->center.z) > kEps) ||
                   (fabs(oa->radius - ob->radius) > kEps) ||
                   (oa->arcFull != ob->arcFull)) {
            kind = XN_NC_DIFF_GEOMETRY;
        }
        if (kind != XN_NC_DIFF_NONE) {
            r.firstDiff = i;
            r.lineA = oa->line;
            r.lineB = ob->line;
            r.diffKind = kind;
            break;
        }
    }
    if ((r.firstDiff < 0) && (a->nOps != b->nOps)) {
        r.firstDiff = n;
        r.diffKind = XN_NC_DIFF_COUNT;
    }
    r.equivalent = (r.firstDiff < 0) ? 1 : 0;
    *out = r;
    return XN_OK;
}

