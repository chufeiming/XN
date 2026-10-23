#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   structfloat.py
 *  模块:   tools（工程工具） / structfloat（结构体承载浮点的入参门禁）
 *  职责:   公共入口以结构体指针承载浮点入参时，该结构体的浮点字段必须被审计过
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **判据来源**：《23 篇》**D-94** —— W45 的 NaN/Inf 审计按**入口签名里的
 *      double/float token** 枚举入口 ⇒ "浮点藏在结构体指针里"的入口**根本没进**
 *      那 31 条名单 ⇒ 属**枚举口径不完整**。本门禁把这一类变成**可清零的清单**。
 *
 *      **判定语义（不靠静态猜测实现有没有写 `isfinite`）**：静态猜测必然误报
 *      （守卫写法五花八门，且"已审计"是**过程事实**不是代码事实）⇒ 采用**审计
 *      台账式**判定：
 *        ① **枚举**：扫 `include/XN/**.h`，找出所有含 `double` 字段的公共结构体；
 *           再扫所有公共入口，找出**以这些结构体指针为入参**的入口 ⇒ 产出
 *           (入口, 结构体, 浮点字段) 三元组清单。
 *        ② **台账**：`tools/structfloat-audit.txt` 记录**已审计并处理完毕**的条目。
 *        ③ **判定**：清单里有、台账里没有 ⇒ **未审计** ⇒ 判红；台账里有、清单里
 *           没有 ⇒ **陈旧条目** ⇒ 判红（台账只减不增，防假绿）。
 *        ④ **rev7**：**族级登记**（第三态）也判**过期**——它必须绑定到至少一个
 *           **当前盲区**键 ⇒ 否则判红（族级行已陈旧：前提「不可逐字段枚举」已
 *           不成立）⇒ 见下「rev7 口径补正」。
 *      ⇒ 门禁语义 =「这一类必须被审计过，审计过的必须登记」：既是**防新增**
 *      （新结构体/新入口自动进清单），也是**驱动清零**（未审计即红）。
 *
 *      **枚举口径（什么算"入参方向"）**：
 *        - 形参为 `const Xxx*` ⇒ **入参方向**（只读入参）⇒ 计入清单。
 *        - 形参为 `Xxx*`（**非 const**）⇒ **出参方向**（结构性出参，调用方可写）
 *          ⇒ **不计入**（`XnEntry_Default(XnEntryOpts*)` 属此类；把出参当入参去
 *          校验就是**过度校验**）。
 *        - **rev3（D-136）**：形参为 `const Xxx**`（**双指针**）⇒ 也是**出参方向**
 *          （调用方交出一个"待填的指针槽"，被调方写 `*out = …`，**不读** `Xxx` 的
 *          任何字段）⇒ **不计入**。旧判据只看类型名前缀 ⇒ 把 `const XnMove** mv`
 *          这类**出参**误判成入参 ⇒ 清单凭空多出 **59 条**假键（`XnMove` 16 /
 *          `XnParamDesc` 39 / `XnDialectTable` 4）⇒ 组员会被要求"审计"一个**根本
 *          不读浮点的入口"，甚至可能给**出参**加守卫（**改写出参方向** ⇒ 违约）。
 *        - **嵌套展开**：结构体里**值类型**的子结构体字段继续展开（深度上限 2），
 *          字段路径用点号记（`pos.tolChord` / `entryDir.x`）；**指针/数组**字段
 *          不展开（那是"间接承载"⇒ 归盲区，见下）。
 *        - **同名结构体按头路径消歧**：公共头里**同名不同义**的结构体存在（Math 族
 *          与 Strategy 族各有一个 `XnTrochoidOpts`）⇒ 只看类型名**无法**判定某个
 *          入口的 `const Xxx*` 指的是哪一族 ⇒ 消歧顺序：**同头优先**（入口与结构体
 *          同一头 ⇒ 精确）→ **唯一名** → **跨头同名 ⇒ 歧义**（不展开字段，转盲区
 *          C 类）。**不消歧就会造出幻觉条目**（把策略族字段挂到 Math 族入口上 ⇒
 *          要求审计一个不存在的字段 ⇒ 审计做了也永远显示"未审计"）。
 *        - **类型别名按别名解析**：`typedef XnVec3 XnAxis;` 这类**类型别名**
 *          （**无花括号**的 typedef）**没有自己的结构体定义** ⇒ 枚举器按类型名
 *          查不到 ⇒ 该字段**不展开** ⇒ 浮点承载**不可见**（D-103：**盲区必须
 *          可见**）。⇒ 枚举器建**别名表**（别名 → 实际结构体），**先按直接名查、
 *          查不到再按别名解析后重查**；**别名链**（`typedef A B; typedef B C;`）
 *          **传递解析**，**成环即判不可展开**（既不挂死也不无限递归）。
 *          **基础类型别名**（`typedef int32_t XnStatus;`）**不产生浮点字段**；
 *          **有结构体定义**的 typedef（`typedef struct { ... } Name;`）**仍按
 *          结构体展开**（不误判成别名）。
 *
 *      **rev6 口径补正（B 类盲区族下沉）**：rev3 之前的枚举器**只认顶层形参**
 *      （`const Xxx*`）与**值类型**嵌套 ⇒ **经结构体成员指针间接到达**的浮点
 *      承载（`XnStockReachQuery.unreach` → `XnUnreach` 的 6 个 double）**枚举
 *      不到** ⇒ 只能做**族级登记** ⇒ 「读则判」的逐字段口径对它们**落不下去**
 *      （W272 实测：`XnStockQuery_Reach` 真读 `XnUnreach.at.x/at.y`，却**写不进**
 *      逐字段登记行）。rev6 把这类**只读路径**下沉为逐字段清单项：
 *        · **方向是判据**：成员 `const T* m;` ⇒ 被调方**只能读** ⇒ 与顶层
 *          `const T*` 形参**同一口径**（入参方向）⇒ 其**标量** double 字段
 *          **可逐字段枚举**（字段路径相对**子结构体自身**，如 `XnUnreach.at.x`）；
 *          成员 `T* m;`（**可写**）⇒ 方向**不可静态判定** ⇒ **仍归盲区**
 *          （rev3 铁律：把出参当入参去校验就是过度校验）。
 *        · **只下沉「B 类盲区族」**：子结构体**自己**带直接 double 字段（盲区四
 *          类的判定口径都是「含直接 double 字段」）⇒ 只下沉工具**确实看不到**的
 *          那一族；浮点全在**值类型嵌套**里的子结构体（不是盲区族）本轮不动。
 *        · **真·盲区仍然盲**：工具**完全看不到**的结构体（如只经**出参方向**缓冲
 *          到达的记录结构体）**不**因 rev6 变成可枚举 ⇒ 盲区机制继续有效 ⇒
 *          `--selftest` 用合成正反例把两侧钉住（⑩⑪⑫⑬）。
 *      **rev6 口径补正（D 类：工具不可见）**：盲区四类（A/B/C + 本类）之外，还
 *      有一族**工具完全看不见**的浮点承载：只经**出参方向**出现（`T* buf` 形参）
 *      或**内嵌**在另一个不可见结构体里的结构体（如工艺判定的记录与日志条目）。
 *      它们**按 rev3 口径本就不是浮点入参**（引擎产出 ⇒ 调用方不提供）⇒
 *      **不产生审计义务** ⇒ 归 **D 类**：**可见**（进 `--list` 的 `#BLIND|` 行与
 *      报告的 D 类段，D-103「盲区必须可见」）但**不判红**（判红＝要求审计一批
 *      按定义不必审计的结构体，且会让共享树在无审计的情况下红一片）⇒ 可逐个以
 *      **族级登记**关闭（关闭即从「待审」移出）。
 *
 *      **族级登记（不可枚举的那一类）**：有些浮点承载**到不了按 (入口, 字段) 枚举
 *      的粒度**——① **类型擦除**：入口形参是 `const void*`（如 `XnStrategy_Run` 的
 *      opts 形参）⇒ `XnSwarfOpts` / `XnTrochoidOpts` / `XnZLevelOpts` 的 18 个
 *      `double` **根本不在清单里**；② **数组/指针间接**：`XnPostOpts.wcsShift[3]`、
 *      `XnLimit` 的四组 6 元数组、`XnJoint` 槽位数组、`XnToolLibEntry.offX/offY/offZ`
 *      （经 `XnToolLib.entries` 指针）⇒ 静态不可逐字段枚举。
 *      ⇒ 台账新增**族级条目**（5 段）：
 *          `STRUCTFLOAT-FAMILY | <结构体[@头路径]> | <理由> | <轮次> | <负责人>`
 *      **语义** = 「该结构体的浮点承载**已整体审计**（含数组/间接承载），但只能经
 *      类型擦除或指针/数组间接路径到达，故按**结构体整体**登记」。
 *      **理由是强制字段**：为空即**坏条目**（拒收）⇒ 防"借族级登记绕过审计"。
 *      `@头路径` 用于**同名结构体消歧**（如 `XnTrochoidOpts@include/XN/Strategy/
 *      Trochoid.h`），无 `@` 则该名下所有头都算覆盖。
 *      **第三态**：族级条目**不判"台账陈旧"**——门禁**枚举不到**它们，若按"台账有
 *      清单无 ⇒ 陈旧"处理，会与"清单有台账无 ⇒ 未审计"**互相矛盾**（既说审计过、
 *      又说没审计过）⇒ 族级登记是**独立的第三态**：已审计、不可枚举、不可陈旧。
 *      **rev6：族级行 ＋ 逐字段行「并存」为合法**——rev6 让部分族级行的结构体
 *      **变为可逐字段枚举** ⇒ 其族级行的「不可逐字段枚举」前提失效 ⇒ 处置取
 *      **并存**（族级行是「已整体审计」，逐字段行是同一条审计的**逐字段细化**）：
 *      逐字段行**既不判陈旧**（键在清单里）**也不判未审计**（族级行覆盖其余
 *      字段）⇒ 二者不矛盾。**为何不批量把族级行升级为逐字段行**：族级理由是按
 *      **结构体**写的，而清单项按 **（入口, 结构体, 字段）** ⇒ 逐条拆分要先按
 *      **入口**重判"哪些入口真读该字段"⇒ 那是**新审计**；无依据的批量拆分＝凭
 *      族级文字臆造逐入口结论＝**假绿** ⇒ 工具改为**提示**哪些族级行已可下沉
 *      （报告的「族级登记已可下沉」段），由审计人按批下沉。
 *
 *      **rev7 口径补正（族级登记**必须绑定到当前盲区**）**：rev6 让部分族级行的结构体
 *      **变为可逐字段枚举** ⇒ 其族级行的「不可逐字段枚举」前提**失效** ⇒ 该族级行成了
 *      **空转**（它声称的那个盲区**已经不存在了**）⇒ 而 rev6 的「族级登记已可下沉」只是
 *      **提示** ⇒ **没有任何门禁会发现它** ⇒ 空转族级行会**长期留在台账里冒充覆盖**。
 *      ⇒ rev7 补一条判据：「**族级登记必须绑定到至少一个当前盲区键，否则判红**」
 *      （红项名：**族级登记过期**）——与 `tools/gates/uncovered-files.txt` 的同族口径
 *      「**登记条目若已不再未受检（被覆盖了）⇒ 判红（登记过期）**」**对称**：
 *      同样的判定方向（登记的前提不成立 ⇒ 判红）、同样的措辞族（**登记过期**）。
 *      ⇒ ★ **这是收紧、不是放宽**：rev7 只**新增**一条判红条件（族级行过期），
 *      **一字未改**既有四条（未审计 / 盲区 / 陈旧 / 坏条目）的任何判定口径 ⇒
 *      任何台账改动都**只可能让红变多**（除非同时补齐逐字段登记）⇒ 不会出现
 *      「改了判据反而变绿」。
 *      ⇒ 「**当前盲区**」= 门禁的**盲区清单**（`--list` 的 `#BLIND|` 行，**A/B/C/D
 *      四类全含**）：D 类（工具**完全看不见**的承载）**也算**当前盲区——族级登记
 *      **正是**它的关闭方式（W284 的口径）⇒ 把 D 类排除在外 ⇒ 会把三条合法登记
 *      判红 ⇒ 那是**误报**，不是收紧。
 *
 *      **rev8 口径补正（W298b）**：修 W294 查出的**三条工具缺陷**——
 *        ① **缺陷 A（高）· `XnProjectSetup` 对门禁完全不可见**——rev6 的「只读
 *          路径下沉」只处理**自己带直接 double 字段**的子结构体 ⇒ 浮点**全在值
 *          类型嵌套**里的子结构体（如 `XnProjectSetup` 的 `stockFrame` /
 *          `stockSize` / `fixtureClearance` 共 18 个 double）**既不下沉、又被
 *          盲区循环「假定已下沉」而 `continue`** ⇒ **零覆盖**（既不在清单、也不
 *          在 `#BLIND|` 里）⇒ 守卫一旦回退，门禁仍绿。
 *          ⇒ rev8 **①** 下沉过滤放宽为**递归**承载浮点（与 `carries_floats` 同
 *          口径）；**②** 盲区循环不再「假定已下沉」——只读指针子结构体**按实际
 *          产出**判定：产出了逐字段项 ⇒ 不是盲区；没产出 ⇒ **落回可见性登记**
 *          （D 类）⇒ **保证未来任何同类结构体不再消失**（D-103「盲区必须可见」）。
 *        ② **缺陷 B（中）· 回调型承载被误标为「内嵌载荷」**——rev7 之前
 *          `parse_decls` **跳过函数指针 typedef** ⇒ 回调的形参**既不入参方向
 *          也不出参方向** ⇒ 落进「内嵌载荷」兜底 ⇒ 门禁对回调承载**零覆盖**。
 *          ⇒ rev8 **采集公共函数指针 typedef 的形参**，方向**相对引擎**判：
 *          `const T*` ⇒ **引擎写/外部读**＝**出方向**（引擎产出 ⇒ 不产生审计
 *          义务）；`T*` ⇒ **外部写/引擎读**＝**入方向**（引擎消费 ⇒ **产生**
 *          审计义务）⇒ 以 **typedef 名**作**伪入口**登记逐字段项
 *          （如 `XnSimClashQueryFn|XnSimClashAnswer.depth`）。
 *        ③ **缺陷 C（低）· D 类 `why` 文案对「无直接上下文」条目不可核**——rev7
 *          对所有「既不在出参载荷、也不在盲区上下文」的条目统一写「内嵌载荷」，
 *          但其中若干条实际是**经父链落到出参/回调只读形参** ⇒ 文案与事实不符。
 *          ⇒ rev8 的 D 类 `why` **按方向分述**，并在**父链**可达时附
 *          「经 `<宿主>.<成员>`（成员形态）⇒ `<宿主>` ⇒ `<入口>`」的父链。
 *      ★ **rev8 只改「可见性」与「方向判定」，不改任何既有红项的判定口径**：
 *        既有四条（未审计 / 盲区 / 陈旧 / 坏条目）与 rev7 的「族级登记过期」
 *        **一字未改** ⇒ 任何台账改动都只可能让红变多。
 *
 *      **盲区计数（盲区必须可见，不能沉默）**：盲区 = 浮点承载**不可逐字段枚举**的
 *      结构体，分四类：**A 擦除**（`*Opts` 选项结构体但无带类型的指针入参可达 ⇒
 *      只能经 `const void*` 路径到达）、**B 间接**（可直接到达但浮点经数组/指针
 *      承载，或经宿主结构的**可写**指针/数组字段到达）、**C 同名歧义**（跨头同名
 *      ⇒ 静态无法判定归属）、**D 不可见**（**rev6**：工具在任何入口上都枚举不到
 *      它的字段 ⇒ 只经**出参方向**出现或**内嵌**在另一个不可见结构体里 ⇒ 按
 *      rev3 口径**不产生审计义务** ⇒ **可见但不判红**，可逐个以族级登记关闭）。
 *      ⇒ 输出给出**盲区结构体数 + 清单**（结构体名 + 头 + 原因）与**族级登记数**
 *      ⇒ "红"变得**可解释**：红 = 未审计（可枚举部分）+ 盲区（不可枚举部分）。
 *
 *      **为什么必须支持族级登记**：不记 ⇒ 审计做过了却永远显示"未审计" ⇒ 下一位
 *      只能**虚登记**（或干脆无视门禁）⇒ **虚登记 = 假绿** ⇒ 比红更坏。⇒ 族级
 *      登记是"**如实记下已做的审计**"的唯一出口，代价是**理由强制**（写明擦除/
 *      间接路径）⇒ 登记人对该结构体的完整性负责。
 *
 *      **台账格式**（`tools/structfloat-audit.txt`，每行一条，`|` 分隔 7 段）：
 *          `STRUCTFLOAT | <入口> | <结构体>.<字段路径> | <处置> | <理由> | <轮次> | <负责人>`
 *          处置取 `GUARD`（已加非有限拒绝）/ `PRE-EXISTING`（既有守卫已覆盖，
 *          判据与错误码原样保留）/ `NA`（该入口**不读**该字段 ⇒ 不适用）/
 *          `STUB`（诚实桩，浮点字段不会被读）。
 *          **登记纪律**：只登记**真正审计并处理完**的条目；**不得**把全树一次性
 *          登记为已审计（那是假绿）⇒ 未审计的条目让门禁**如实红着**，作为下一批
 *          的驱动。台账是**只追加**的（多组并发追加 ⇒ 谁都不许重排/删改他人行）。
 *
 *      **如何新增登记**：审计完一个 (入口, 结构体, 字段) 后在台账里加一行；键
 *          （入口 + `结构体.字段路径`）必须与本脚本的清单**逐字一致**——用
 *          `--list` 打印清单来抄，别手打。**族级条目**的键是 `结构体[@头路径]`，
 *          盲区清单用 `--list` 输出的 `#BLIND|` 行抄。
 *
 *      **只读仓库**：本脚本只读 `include/XN/**` 与自己的台账文件，不改动仓库
 *          其它任何文件。
 *
 *      **两个必踩的坑（后来者请先读这一段）**：
 *        ① **台账假绿**——`const XnTool*` 也是**入参方向** ⇒ `XnTool` 的 14 个
 *           `double` 字段会进清单（属 Tool 层，本组**没有审计**）⇒ 若台账按
 *           **入口**登记，就会把"别的层的、没审计过的字段"登记成已处理 ⇒ **假绿**。
 *           ⇒ **台账必须按结构体粒度对齐**：只登记本批**真正审计过的结构体**的
 *           条目，其余（别的层的结构体）留在"未审计"清单里让门禁红着。
 *        ② **键定义内部不一致**——清单项的键若含入口前缀、而判定时又拼一次
 *           前缀，则**每一条**都会误判成"未审计"（本脚本初版即如此：988 条全部
 *           误报未审计 + 全部误报陈旧）。⇒ **键必须有单一真源**：清单项存
 *           `结构体.字段`，比较时统一拼成 `入口|结构体.字段`。
 *------------------------------------------------------------------------------
 *  依赖:   Python 3.8+（仅标准库 argparse/json/os/re/sys/tempfile/time/pathlib）
 *          + 本目录 ghostapi.py 的 C++ 扫描器（注释/字符串剥离、预处理置空）
 *  导出:   CLI：structfloat.py [--root <源码根>] [--ledger <台账>] [--list] [--json]
 *                   [--selftest]
 *  不变量: 同一棵树两次运行**输出逐字节相同**（遍历按路径排序、输出按键排序）；
 *          台账不得有未命中的条目；只读仓库（只写自己的台账文件）；
 *          **别名成环不得挂死**（枚举必终止）
 *  线程:   单线程（离线工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev8  **修 W294 查出的三条工具缺陷**（W298b）：
 *                   ① **缺陷 A（高）**——`XnProjectSetup`（18 个 double，全在
 *                      **值类型嵌套**里）对门禁**零覆盖**（rev6 下沉只认「自己带
 *                      直接 double」的子结构体 ⇒ 不下沉；盲区循环又「假定它已被
 *                      下沉」⇒ `continue` ⇒ 既不在清单也不在 `#BLIND|` 里）。
 *                      ⇒ **下沉过滤放宽为递归**（与 `carries_floats` 同口径）＋
 *                      **盲区循环按实际产出判定**（只读指针子结构体没产出逐字段项
 *                      ⇒ **落回 D 类可见性登记**）⇒ **保证未来同类结构体不再消失**。
 *                   ② **缺陷 B（中）**——**公共函数指针 typedef** 的形参被 rev7
 *                      之前的 `parse_decls` **跳过** ⇒ 回调承载被误标「内嵌载荷」
 *                      ⇒ 免除了审计义务。⇒ **采集回调 typedef 的形参**，方向
 *                      **相对引擎**判（`const T*`＝引擎写/外部读＝**出方向**；
 *                      `T*`＝外部写/引擎读＝**入方向**）⇒ `T*` 侧以 **typedef 名**
 *                      作伪入口登记逐字段项。
 *                   ③ **缺陷 C（低）**——D 类 `why` 文案按**方向分述**（出参 /
 *                      双指针出参槽 / 回调只读形参 / 父链 / 内嵌），并在父链可达时
 *                      附「经 `<宿主>.<成员>`（成员形态）⇒ `<宿主>` ⇒ `<入口>`」。
 *                   ⇒ **既有四条判据与 rev7 的「族级登记过期」口径一字未改**
 *                      （只改可见性与方向判定）⇒ 台账改动只可能让红变多。
 *                   ⇒ `--selftest` 增 **6 项**（⑰…㉒）⇒ **既有项一条不破**。
 *      2026-10-23  rev7  **「族级登记过期」判据（族级行必须绑定到当前盲区）**：
 *                   ① **判据缺口**——rev6 的「族级登记已可下沉」只是**提示**，**没有任何
 *                   门禁会发现空转族级行**（族级行声称的盲区已不存在 ⇒ 它在台账里
 *                   **长期冒充覆盖**）⇒ W289 集成态预演实测：**族级 38 条中只有 22 条**
 *                   绑到 A/B 类当前盲区（另 3 条绑 D 类）⇒ **13 条完全空转**。
 *                   ⇒ 新增判据「**族级登记必须绑定到至少一个当前盲区键，否则判红**」
 *                   （红项：**族级登记过期**）⇒ 与 `tools/gates/uncovered-files.txt`
 *                   的「**登记条目若已不再未受检 ⇒ 判红（登记过期）**」**同族对称**
 *                   （同方向、同措辞族）⇒ ★ **收紧**（只新增判红条件，既有四条口径
 *                   一字未改 ⇒ 台账改动只可能让红变多）。
 *                   ② **台账核销**：13 条空转族级行**逐条有据**处置——12 条**下沉**
 *                   （补 **78** 条逐字段登记，键由 `--list` 程序化抄取，处置逐条
 *                   取源码事实：GUARD / PRE-EXISTING / NA / STUB）＋ 1 条**别名重复
 *                   登记**（`XnHsmOpts` 是 `XnTrochoidOpts` 的 typedef 别名 ⇒ 其对应
 *                   盲区已由 `XnTrochoidOpts` 族级行绑定 ⇒ 删除不丢覆盖）。
 *                   ③ **selftest 增 3 项**（空转族级登记 **必须**判红 ＋ 红项**指向该行**
 *                   ＋ 正常绑定盲区 **不得**判红）⇒ 既有项**一条不破**（⑭ 的**夹具**
 *                   换成**同形的合法并存案例**：B 类盲区 ＋ 逐字段行并存 —— rev6 原夹具
 *                   的族级行绑在**已可枚举**的结构体上 ⇒ 在 rev7 下本就判红 ⇒ 判据
 *                   **内容不变**（并存 ⇒ 不判陈旧 · 不判未审计 · 不判族级过期））
 *                   ⇒ **31 项全绿**（RC=0）。
 *      2026-10-23  rev6  **B 类盲区族下沉为逐字段 ＋ D 类（工具不可见）可见化**：
 *                   ① **只读路径下沉**——经 `const T*` 成员间接到达的结构体，其
 *                   **标量** double 字段**下沉**为 (入口, 结构体, 字段) 清单项
 *                   （字段路径相对子结构体自身，如 `XnUnreach.at.x`）；**可写**
 *                   成员（方向不可静态判定）**仍归盲区** ⇒ 真·盲区不被误枚举。
 *                   实测：清单 1115 → **1194** 条（**+79**），**0 条键消失**；
 *                   新增键分布在 **12** 个结构体上（全部有族级登记）⇒ 未审计
 *                   **0** 条 ⇒ 门禁仍绿。② **D 类**：工具**完全看不见**的浮点承载
 *                   （只经出参方向出现 / 内嵌载荷）**进盲区清单**（D-103 可见）
 *                   但按 rev3 口径**不判红**（可见 44 个：已族级登记 1 / 待审 43
 *                   ⇒ 随族级登记逐个关闭）。③ **族级行 ＋ 逐字段行并存为合法**
 *                   （工具新增「族级登记已可下沉」提示段，不批量升级 ⇒ 批量拆分
 *                   需按入口重判＝新审计 ⇒ 无依据的拆分＝假绿）。
 *                   `--selftest` 增 **5 项**（只读下沉/可写不下沉且仍报盲区/出参
 *                   载荷不可枚举但可见/D 类可见不判红/族级与逐字段并存）⇒
 *                   **27 项全绿**（RC=0）。
 *      2026-10-23  rev4  **「重复键＝坏条目」死规则修复**（W240 / P5）：查表键与写表键
 *                   **不同形** ⇒ 恒不命中 ⇒ 台账纪律「重复键＝坏条目」**当前无有效守门**。
 *                   机理：原 `:631` 查**裸 `key`**（`结构体.字段`），而 `:634` 写
 *                   **`f"{entry}|{key}"`**（入口 + 键）⇒ 两种键永不相等 ⇒ **两条完全
 *                   相同的登记不会被判为坏条目**（W238 实测：table=1 条 / bad=0 条）。
 *                   ⇒ 修法：查表键改为与写表键**同形**（`f"{entry}|{key}"`）——台账
 *                   条目的身份就是**「入口 + 键」双键**（与 rev3 的陈旧判定同口径）。
 *                   ⚠️ **为什么不是裸键**：真实台账 1040 行里裸键重复 **234** 种、双键
 *                   重复 **0** 种 ⇒ 若误用裸键判据，真实台账会凭空多出 234 种误报 ⇒
 *                   ⇒ 必须同时钉住**阴性对照**（不同入口同字段**不得**误报）。
 *                   ⇒ `--selftest` 补 **2 项**（同键重复**必须**报坏条目 + 不同入口同
 *                   字段**不得**误报）⇒ `--selftest` 14 项全绿（RC=0）。
 *      2026-10-20  rev3  **出参方向判据修复 + 陈旧判定改双键**（D-136）：① **入参
 *                   方向要求指针深度恰为 1**——`const Xxx**` 是**出参方向**（被调方
 *                   写 `*out = …`，不读 `Xxx` 的字段）⇒ 旧判据（只看类型名前缀）
 *                   把出参误判成入参 ⇒ 清单凭空多出 **59 条**假键（`XnMove` 16 /
 *                   `XnParamDesc` 39 / `XnDialectTable` 4）⇒ 实测清单 1112 → **1053**
 *                   （入口 162 → **146**），未审计 113 → **97**；`XnParamDesc` 的
 *                   浮点因此**只经指针间接到达** ⇒ 归入**盲区 B**（盲区 7 → **8**，
 *                   **可见**，D-103）。② **陈旧判定按「入口 + 键」双键**——台账条目
 *                   的身份就是双键；旧判据只看「结构体.字段」⇒ 同一结构体的**另一个**
 *                   入口还在枚举就掩盖了陈旧 ⇒ 已登记的**出参方向假键**永远清不掉。
 *                   ⇒ 依双键判定撤除 **43 条**陈旧登记（39 条 `XnParamDesc` +
 *                   4 条 `XnDialect_Find`/`_Builtin`）。③ **擦除路径**同样收紧
 *                   （`const void*` 不匹配 `const void**`）。④ **自测补 2 项**
 *                   （双指针出参不产生浮点键 + 同入口单指针入参仍展开）⇒
 *                   `--selftest` 12 项全绿（RC=0）。
 *      2026-10-20  rev2  **类型别名盲区修复**（D-103「盲区必须可见」）：枚举器
 *                   补**类型别名**解析（`typedef XnVec3 XnAxis;` 这类**无花括号**
 *                   的 typedef）⇒ 别名字段**不再不可见**。实测：清单 989 → 1112
 *                   （**+123** 条新可见键，入口 159 → 162，**0 条键消失**）；
 *                   其中 **+42** 条已被 W75 的两条**族级登记**覆盖（`XnIkOpts`
 *                   的 `work.z.*` 21 条 + `XnIkRotCtx` 的 `target.*` 21 条）⇒
 *                   W75 当批"守卫连同刀轴一并判"的成果**现在可见**；**+81** 条
 *                   为**新增未审计**（盲区变可见 ⇒ 门禁红变多，**正确**）。
 *                   **别名链**传递解析、**成环**判不可展开（不挂死）、**基础类型
 *                   别名**不产生浮点字段、**带结构体定义**的 typedef 仍按结构体
 *                   展开 ⇒ 5 组正反例 + 3 项解析器判据进 `--selftest`（RC=0）。
 *      2026-10-20  rev1  初版（门禁工具组：把 D-94 的第三类浮点入参变成永久门禁）
==============================================================================
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import re
import sys
import tempfile
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Set, Tuple

try:
    from ghostapi import blank_preprocessor, strip_comments_and_strings
except ImportError:                                  # pragma: no cover
    print("ERROR: structfloat.py 依赖同目录的 ghostapi.py（文本剥离器真值源）。"
          "请确认 tools/ 下两个文件都在，并以 `python tools/structfloat.py` 运行"
          "（脚本目录须在 sys.path 上）。", file=sys.stderr)
    raise

ROOT = Path(__file__).resolve().parent.parent

# 嵌套展开的深度上限：顶层结构体 + 一层子结构体（`pos.tolChord` / `entryDir.x`）
MAX_DEPTH = 2

# 公共结构体：`typedef struct [XnName] { ... } [Alias];`
RE_STRUCT_OPEN = re.compile(r"typedef\s+struct\s+(?:Xn[A-Za-z0-9_]+\s*)?\{")
# 结构体字段：`[const] Type [*]name[array];`（一行一条）
#   1=是否 const（**指向物**只读 ⇒ 被调方只能读 ⇒ 入参方向）2=类型
#   3=是否指针 4=字段名 5=是否数组
# **rev6**：`const` 必须**单独捕获**——成员的方向判定（只读路径 ⇒ 可逐字段枚举）
# 全靠它（`const T* m;` 与 `T* m;` 在 rev3 口径下是**两种方向**：前者只读 ⇒
# 入参方向；后者可写 ⇒ 出参方向可能 ⇒ 方向不可静态判定）。
RE_FIELD = re.compile(
    r"^\s*(const\s+)?([A-Za-z_]\w*)\s*(\*)?\s*(\w+)\s*(\[[^\]]*\])?\s*;", re.M)
# 公共入口声明：`XnName(params);`（声明式；`{` 开头的定义不进本扫描面）
RE_DECL = re.compile(r"\b(Xn[A-Za-z0-9_]*)\s*\(([^;{()]*(?:\([^()]*\)[^;{()]*)*)\)\s*;")
# 形参里的结构体指针：`[const] Type* name`
# **rev2（D-136）：指针深度必须恰为 1**——`const T**` 是**出参方向**（调用方交出
# 一个"待填的指针槽"，被调方写 `*out = …`）⇒ 被调方**不读** `T` 的任何字段 ⇒
# **不是入参方向** ⇒ 不得枚举其浮点承载。旧判据（只看类型名前缀）把
# `const XnMove** mv` 这类**出参**误判成入参 ⇒ 清单凭空多出 **72 条**假键
# （XnMove 16 / XnParamDesc 39 / XnIkStation 13 / XnDialectTable 4）。
RE_PARAM_PTR = re.compile(r"(?:^|,)\s*(const\s+)?([A-Za-z_]\w*)\s*(\*+)\s*(\w+)?")
# **rev8（W298b）**：**公共函数指针 typedef**——`typedef R (*Fn)(params);`
# 回调 typedef 的形参是**引擎与外部实现方之间的数据面** ⇒ 它是一个**入参方向
# 入口**（rev7 之前 `parse_decls` 直接跳过它们 ⇒ 回调承载的浮点**零覆盖**）。
RE_FNPTR = re.compile(r"typedef\s+[A-Za-z_]\w*\s*\(\s*\*\s*(Xn[A-Za-z0-9_]*)\s*\)\s*\(")
# 类型别名：`typedef <已有类型> <新名>;`（**无花括号** ⇒ 该 typedef **不是**结构体定义）
RE_ALIAS = re.compile(r"^\s*typedef\s+([A-Za-z_]\w*)\s+([A-Za-z_]\w*)\s*;", re.M)
# C/C++ 关键字：出现在 typedef 的**类型位**时**不是别名**——`typedef struct X Y;` 是
# **前向声明**，`typedef void (*Fn)(void);` 是**函数指针**（两者都不进别名表）。
C_KEYWORDS = frozenset({
    "auto", "bool", "char", "const", "double", "enum", "extern", "float", "inline",
    "int", "long", "restrict", "short", "signed", "static", "struct", "union",
    "unsigned", "void", "volatile",
})
# 别名链的最大长度（**防环兜底**）：链长超出 ⇒ 与成环同处理（判不可解析）。
MAX_ALIAS_CHAIN = 32

# 处置类别（台账第 4 段）
DISPOSITIONS = ("GUARD", "PRE-EXISTING", "NA", "STUB")


# ── 文本预处理 ────────────────────────────────────────────────────────────────
def read_code(path: Path) -> str:
    """读公共头并做扫描前处理（剥注释/字符串、置空预处理行）。"""
    text = path.read_text(encoding="utf-8", errors="replace")
    return blank_preprocessor(strip_comments_and_strings(text))


def parse_structs(code: str) -> Dict[str, List[Tuple[str, str, bool, bool, bool]]]:
    """扫出公共结构体 → [(字段名, 类型名, 是否指针, 是否数组, 是否 const)]。

    **数组字段保留**（它们是浮点承载，只是**不可逐字段枚举**⇒ 归族级登记）；
    **指针字段保留**（用于识别"经指针间接到达"的盲区）。
    **rev6**：**const 也要保留**——`const T* m;` 的指向物只读 ⇒ 被调方**只能读**
    ⇒ 与顶层 `const T*` 形参同一口径（入参方向）⇒ 其浮点可**逐字段**枚举；
    而 `T* m;` 可写 ⇒ 方向**不可静态判定** ⇒ 仍归盲区（rev3 口径：把出参当
    入参去校验就是过度校验）。
    """
    out: Dict[str, List[Tuple[str, str, bool, bool, bool]]] = {}
    for m in RE_STRUCT_OPEN.finditer(code):
        depth = 1
        i = m.end()
        while i < len(code) and depth > 0:
            if code[i] == "{":
                depth += 1
            elif code[i] == "}":
                depth -= 1
            i += 1
        if depth != 0:
            continue
        body = code[m.end():i - 1]
        tail = code[i:]
        name_m = re.match(r"\s*(Xn[A-Za-z0-9_]+)\s*;", tail)
        if name_m is None:
            continue
        name = name_m.group(1)
        fields: List[Tuple[str, str, bool, bool, bool]] = []
        for fm in RE_FIELD.finditer(body):
            fields.append((fm.group(4), fm.group(2),
                           fm.group(3) is not None,
                           fm.group(5) is not None,
                           fm.group(1) is not None))
        out[name] = fields
    return out


def parse_aliases(code: str) -> List[Tuple[str, str]]:
    """扫出**类型别名** → [(别名, 被别名的类型名)]。

    **只认"无花括号"的 typedef**：`typedef struct { ... } Name;` 是**结构体定义**
    （由 `parse_structs` 展开，**不得**误判成别名）；`typedef struct X Y;` 是
    **前向声明**（类型位是关键字 `struct` ⇒ 拒收）；`typedef void (*Fn)(void);` 是
    **函数指针**（形态不匹配 ⇒ 拒收）。
    **基础类型别名**（`typedef int32_t XnStatus;`）**进表但不解结构**——它不产生
    浮点字段（解析到它时按"非结构体"收口）。
    """
    out: List[Tuple[str, str]] = []
    for m in RE_ALIAS.finditer(code):
        target, alias = m.group(1), m.group(2)
        if target in C_KEYWORDS:
            continue
        out.append((alias, target))
    return out


def resolve_alias(name: str, alias_map: Dict[str, Tuple[str, str]]
                  ) -> Optional[Tuple[str, str]]:
    """沿**别名链**解析 `name` → (最终类型名, 该 typedef 所在头)；不可解析 ⇒ None。

    **成环即止**：`typedef A B; typedef B A;` ⇒ 链上出现重复名 ⇒ 返回 None
    （**不可展开**）⇒ 既不挂死也不无限递归；`MAX_ALIAS_CHAIN` 另设长度兜底。
    **基础类型别名**正常解析到 `int32_t` 之类（调用方按"非结构体"收口）。
    """
    seen: Set[str] = set()
    cur, hdr = name, ""
    for _ in range(MAX_ALIAS_CHAIN):
        if cur in seen:
            return None                     # 别名成环 ⇒ 不可展开
        seen.add(cur)
        nxt = alias_map.get(cur)
        if nxt is None:
            return (cur, hdr)               # 链尾：cur 就是真实类型名
        cur, hdr = nxt
    return None                             # 链超长 ⇒ 不可展开


def parse_decls(code: str) -> List[Tuple[str, str]]:
    """扫出公共入口声明 → [(函数名, 形参串)]（跳过函数指针 typedef）。"""
    out: List[Tuple[str, str]] = []
    for m in RE_DECL.finditer(code):
        fn, params = m.group(1), m.group(2)
        if "(*" in params:
            continue                  # 函数指针：不是公共入口
        out.append((fn, params))
    return out


def parse_fnptrs(code: str) -> List[Tuple[str, str]]:
    """扫出**公共函数指针 typedef** → [(typedef 名, 形参串)]。

    **rev8（W298b · 缺陷 B）**：回调 typedef 的形参是**引擎与外部实现方之间的
    数据面**——`const T*` ⇒ **引擎写/外部读**（引擎产出 ⇒ 出方向）；
    `T*` ⇒ **外部写/引擎读**（引擎消费 ⇒ **入方向** ⇒ **产生审计义务**）。
    rev7 之前 `parse_decls` **跳过**它们 ⇒ 回调承载的浮点既不入参方向也不出参
    方向 ⇒ 落进「内嵌载荷」兜底 ⇒ 门禁对它**零覆盖**。

    **形参串按括号配平截取**（形参里可能再嵌一层括号）。
    """
    out: List[Tuple[str, str]] = []
    for m in RE_FNPTR.finditer(code):
        name = m.group(1)
        i = m.end()                  # 指向形参串的 `(` **之后**
        start = i
        depth = 1
        while i < len(code) and depth > 0:
            if code[i] == "(":
                depth += 1
            elif code[i] == ")":
                depth -= 1
            i += 1
        if depth != 0:
            continue                  # 括号不配平 ⇒ 不可解析
        out.append((name, code[start:i - 1]))
    return out


# ── 浮点字段收集 ──────────────────────────────────────────────────────────────
def float_fields(structs: Dict[Tuple[str, str], List[Tuple[str, str, bool, bool, bool]]],
                 key: Tuple[str, str], depth: int = 0, prefix: str = "",
                 resolver: Optional[Callable[[str, str],
                                             Optional[Tuple[str, str]]]] = None
                 ) -> List[str]:
    """结构体携带的**标量**浮点字段路径（值类型子结构体展开一层）。

    **数组字段不在此列**（`double x[6];` 的元素不是"字段"⇒ 不可逐字段枚举⇒
    归族级登记）；**指针字段不在此列**（指向另一个结构体⇒ 属"间接承载"）。
    `resolver` 把**字段的类型名**解析成可展开的结构体键（**含类型别名**）⇒
    `typedef XnVec3 XnAxis;` 的字段 `XnAxis z;` 与 `XnVec3 z;` **同口径**展开。
    """
    res: List[str] = []
    for fname, ftype, is_ptr, is_array, _is_const in structs.get(key, []):
        if ftype == "double":
            if not is_array:
                res.append(prefix + fname)
            continue
        if is_ptr or is_array:
            continue
        sub = None
        if resolver is not None:
            sub = resolver(ftype, key[1])
        if sub is not None and sub in structs and depth < MAX_DEPTH:
            res.extend(float_fields(structs, sub, depth + 1, prefix + fname + ".",
                                    resolver))
    return res


# ── 枚举清单 ──────────────────────────────────────────────────────────────────
def collect(root: Path) -> Dict[str, object]:
    """枚举清单、盲区与统计。

    @return 字典：items（清单）/ blind（盲区结构体）/ conflicts（同名键歧义）/
            stats（计数）。清单按 (入口, 结构体, 字段) 排序 ⇒ 两次运行逐字节相同。
    """
    inc = root / "include" / "XN"
    structs: Dict[Tuple[str, str], List[Tuple[str, str, bool, bool]]] = {}
    by_name: Dict[str, List[str]] = {}
    alias_map: Dict[str, Tuple[str, str]] = {}   # 别名 → (实际类型名, typedef 所在头)
    alias_conflicts: List[str] = []
    decls: List[Tuple[str, str, str]] = []      # (函数名, 形参串, 头文件相对路径)
    fnptrs: List[Tuple[str, str, str]] = []      # (typedef 名, 形参串, 头文件相对路径)
    headers = 0
    for p in sorted(inc.rglob("*.h")):
        headers += 1
        code = read_code(p)
        rel = p.relative_to(root).as_posix()
        for name, fields in parse_structs(code).items():
            structs.setdefault((name, rel), fields)
            by_name.setdefault(name, []).append(rel)
        for alias, target in parse_aliases(code):
            prev = alias_map.get(alias)
            if prev is not None and prev[0] != target:
                # 同名别名指向**不同目标** ⇒ 静态不可判定 ⇒ 剔除（不可解析）
                alias_conflicts.append(f"{alias} ⇒ {prev[0]}（{prev[1]}）"
                                       f" / {target}（{rel}）")
                alias_map.pop(alias, None)
                continue
            alias_map.setdefault(alias, (target, rel))
        for fn, params in parse_decls(code):
            decls.append((fn, params, rel))
        # **rev8（W298b · 缺陷 B）**：公共**函数指针 typedef** 也是数据面 ⇒ 采集
        for fn, params in parse_fnptrs(code):
            fnptrs.append((fn, params, rel))

    def struct_key(ftype: str, host_rel: str) -> Optional[Tuple[str, str]]:
        """类型名 → 可展开的结构体键 (名, 头)；静态不可判定 ⇒ None。

        **先按直接名查**（该类型自己有结构体定义）→ 查不到则**按别名解析后重查**
        （`typedef XnVec3 XnAxis;` ⇒ `XnAxis` 展开为 `XnVec3` 的字段集）。
        消歧顺序沿用「枚举口径」：**同头优先** → **唯一名** → **跨头同名 ⇒ 歧义**。
        """
        cands = by_name.get(ftype, [])
        if cands:
            if host_rel in cands:
                return (ftype, host_rel)
            if len(cands) == 1:
                return (ftype, cands[0])
            return None
        tgt = resolve_alias(ftype, alias_map)
        if tgt is None:
            return None                      # 成环 / 链超长 / 未知类型
        tname, theader = tgt
        tcands = by_name.get(tname, [])
        if not tcands:
            return None                      # 基础类型别名（`typedef int32_t XnStatus;`）
        if theader in tcands:
            return (tname, theader)
        if len(tcands) == 1:
            return (tname, tcands[0])
        return None

    def resolve(typ: str, rel: str) -> List[Tuple[str, str]]:
        """入口所在头 `rel` 里的类型名 `typ` 解析成 (名, 头) 列表。

        **类型别名同样解析**：`const XnAxis*` ⇒ 解析为 `XnVec3`（其字段集）⇒ 键的
        结构体名取**解析后的真实结构体**（与嵌套展开的「字段名按原文」一致）。
        """
        cands = by_name.get(typ, [])
        if rel in cands:
            return [(typ, rel)]
        if len(cands) == 1:
            return [(typ, cands[0])]
        tgt = resolve_alias(typ, alias_map)
        if tgt is None:
            return []
        tname, theader = tgt
        tcands = by_name.get(tname, [])
        if theader in tcands:
            return [(tname, theader)]
        if len(tcands) == 1:
            return [(tname, tcands[0])]
        return []                      # 跨头同名 ⇒ 歧义（盲区 C）

    # 可达性：`const Xxx*` 入参 ⇒ 该结构体（按 名+头）**直接可达**。
    # **同名消歧规则**：公共头里**同名不同义**的结构体存在（如 Math 族与
    # Strategy 族各有一个 `XnTrochoidOpts`）⇒ 只看类型名**无法**判定某个入口
    # 的 `const Xxx*` 指的是哪一族 ⇒ 消歧顺序：**同头优先**（入口与结构体在
    # 同一头 ⇒ 精确）→ **唯一名**（全树只有一族）→ **跨头同名 ⇒ 歧义**
    # （不展开字段，转入盲区 C：静态不可枚举）。
    reachable: Set[Tuple[str, str]] = set()
    entry_count = 0
    decls_by_entry: List[Tuple[str, Set[str], str]] = []
    for fn, params, rel in decls:
        in_params: Set[str] = set()
        for pm in RE_PARAM_PTR.finditer(params):
            constness, typ, stars = pm.group(1), pm.group(2), pm.group(3)
            # **rev2（D-136）：指针深度 > 1 ⇒ 出参方向**（`const T**` 的被调方写
            # `*out = …`，**不读** `T` 的字段）⇒ 不是入参方向 ⇒ 不枚举。
            if len(stars) != 1:
                continue
            # **别名形参也要算数**（`const XnAxis*` ⇒ 解析得到 `XnVec3`）⇒ 用
            # `resolve` 判"能否解析到一个结构体"，而不是"名字是否在 by_name 里"
            # （基础类型别名 `const XnStatus*` 解析不到结构体 ⇒ 不计入）。
            if constness and resolve(typ, rel):
                in_params.add(typ)
        if not in_params:
            continue
        entry_count += 1
        decls_by_entry.append((fn, in_params, rel))

    # ── **rev8（W298b · 缺陷 B）**：**公共函数指针 typedef** 也是入参方向入口 ──
    # 回调 typedef 的形参是**引擎与外部实现方之间的数据面** ⇒ 方向**相对引擎**判：
    #   · `const T*` ⇒ 引擎写、外部读 ⇒ **出方向**（引擎产出 ⇒ 不产生审计义务）
    #   · `T*`       ⇒ 外部写、引擎读 ⇒ **入方向**（引擎消费 ⇒ **产生**审计义务）
    # rev7 之前 `parse_decls` **跳过**函数指针 typedef ⇒ 回调承载的浮点**既不
    # 入参方向也不出参方向** ⇒ 落进「内嵌载荷」兜底 ⇒ 门禁对它**零覆盖**
    # （W294 缺陷 B）⇒ rev8 把 `T*` 侧登记成**伪入口**（**入口名 = typedef 名**：
    # 回调契约本身就是公共面 ⇒ 键可读、可抄、可核）。
    for fn, params, rel in fnptrs:
        in_params: Set[str] = set()
        for pm in RE_PARAM_PTR.finditer(params):
            constness, typ, stars = pm.group(1), pm.group(2), pm.group(3)
            if len(stars) != 1 or constness:
                continue                # `const T*` = 引擎写/外部读 ⇒ 出方向
            if resolve(typ, rel):
                in_params.add(typ)
        if not in_params:
            continue
        entry_count += 1
        decls_by_entry.append((fn, in_params, rel))

    for fn, in_params, rel in decls_by_entry:
        for typ in sorted(in_params):
            for key in resolve(typ, rel):
                reachable.add(key)

    def child_keys(typ: str, srel: str) -> Tuple[List[Tuple[str, str]],
                                                      List[Tuple[str, str]],
                                                      List[Tuple[str, str]]]:
        """结构体 (typ, srel) 的子结构体：值类型 / 只读间接 / 可写间接。

        **类型别名同样计入**（`XnAxis z;` ⇒ 子结构体是 `XnVec3`）⇒ 别名字段的
        浮点**随宿主进清单** ⇒ 不再是"看不见的承载"。
        **rev6**：指针/数组成员按**方向**拆开——
          · **只读**（`const T* m;` / `const T m[N];`）⇒ 被调方**只能读** ⇒ 与
            顶层 `const T*` 形参同一口径（入参方向）⇒ 其浮点**可逐字段**枚举；
          · **可写**（`T* m;` / `T m[N];`）⇒ 方向**不可静态判定**（被调方可以
            写 `*m`）⇒ 仍归盲区（rev3 口径：把出参当入参去校验就是过度校验）。
        """
        val: List[Tuple[str, str]] = []
        ind_ro: List[Tuple[str, str]] = []
        ind_rw: List[Tuple[str, str]] = []
        for _f, ftype, is_ptr, is_array, is_const in structs.get((typ, srel), []):
            if ftype == "double":
                continue
            target = struct_key(ftype, srel)
            if target is None:
                continue
            if is_ptr or is_array:
                (ind_ro if is_const else ind_rw).append(target)
            else:
                val.append(target)
        return val, ind_ro, ind_rw

    def value_closure(seeds: Set[Tuple[str, str]]) -> Set[Tuple[str, str]]:
        """值类型闭包：种子 + 其**值类型**嵌套的结构体（可随宿主展开）。"""
        out: Set[Tuple[str, str]] = set()
        stack = list(seeds)
        while stack:
            key = stack.pop()
            if key in out:
                continue
            out.add(key)
            val, _ro, _rw = child_keys(key[0], key[1])
            stack.extend(val)
        return out

    def carries_floats(key: Tuple[str, str]) -> bool:
        """结构体是否**承载浮点**：有直接 double 字段，或经**值类型**嵌套承载。

        **rev6**：盲区四类的判定口径是「含直接 double 字段」；D 类（工具不可见）
        改用**递归口径**——否则「浮点全在值类型嵌套里」的载荷（如工程设置类
        结构体）会**既不可见也不可枚举**⇒ 违反 D-103「盲区必须可见」。

        **rev8（W298b · 缺陷 A ①）**：本口径同时用作**下沉过滤**——rev6 只下沉
        「自己带直接 double」的子结构体 ⇒ 浮点**全在值类型嵌套**里的子结构体
        （`XnProjectSetup` 的 18 个 double）**既不下沉、又被盲区循环「假定已
        下沉」而跳过** ⇒ 门禁对它**零覆盖**。⇒ 下沉过滤与盲区可见性**同口径**
        （都是 `carries_floats`）⇒ 任何承载浮点的只读指针子结构体都**要么**被
        下沉为逐字段项、**要么**落回可见性登记 ⇒ **不再消失**。
        """
        seen: Set[Tuple[str, str]] = set()
        stack = [key]
        while stack:
            k = stack.pop()
            if k in seen:
                continue
            seen.add(k)
            for _f, ftype, is_ptr, is_array, _c in structs.get(k, []):
                if ftype == "double":
                    return True
                if is_ptr or is_array:
                    continue
                sub = struct_key(ftype, k[1])
                if sub is not None and sub in structs:
                    stack.append(sub)
        return False

    # 可枚举闭包 E：直接可达的结构体 + 其**值类型**嵌套的结构体
    # （值类型子结构体的浮点随宿主进入清单 ⇒ **不是**盲区）。
    enum_set: Set[Tuple[str, str]] = value_closure(reachable)

    # 间接可达：E 中某结构体以**指针/数组**引用的结构体（**rev6 按方向拆开**）。
    indirect_ro: Set[Tuple[str, str]] = set()
    indirect_rw: Set[Tuple[str, str]] = set()
    for key in enum_set:
        _val, ro, rw = child_keys(key[0], key[1])
        indirect_ro.update(ro)
        indirect_rw.update(rw)

    items: List[Dict[str, str]] = []
    seen: Set[Tuple[str, str, str]] = set()
    field_owner: Dict[Tuple[str, str], str] = {}   # (结构体, 字段) → 头（查歧义）
    conflicts: List[Dict[str, str]] = []

    def add_item(fn: str, sname: str, field: str, srel: str) -> None:
        """登记一条清单项（键 = 入口 + 结构体.字段路径；重复即去重）。"""
        key = (fn, sname, field)
        if key in seen:
            return
        seen.add(key)
        items.append({
            "entry": fn,
            "struct": sname,
            "field": field,
            "key": f"{sname}.{field}",
            "path": srel,
        })
        owner = field_owner.get((sname, field))
        if owner is None:
            field_owner[(sname, field)] = srel
        elif owner != srel:
            # 同名结构体 + 同名字段 ⇒ 台账键歧义（如两族 XnTrochoidOpts）
            conflicts.append({
                "struct": sname, "field": field,
                "paths": f"{owner}, {srel}",
            })

    closure_cache: Dict[Tuple[str, str], Set[Tuple[str, str]]] = {}
    # **rev6 新下沉为可枚举**的结构体（工具原先**看不到**其字段 ⇒ 族级行的
    # 「不可逐字段枚举」前提在此失效 ⇒ 可下沉为逐字段行）。
    ext_children: Set[Tuple[str, str]] = set()

    for fn, in_params, rel in decls_by_entry:
        for typ in sorted(in_params):
            for typ2, srel in resolve(typ, rel):
                # ① 直接可达：字段路径相对**宿主**（值类型嵌套展开）
                for field in float_fields(structs, (typ2, srel), 0, "", struct_key):
                    add_item(fn, typ2, field, srel)
                # ② **rev6**：宿主闭包内**只读路径**间接到达的子结构体 ⇒ 其
                #    **标量** double 字段**下沉**为逐字段清单项（字段路径相对
                #    **子结构体自身**，如 `XnUnreach.at.x`）。
                #    **只下沉"工具完全看不到"的那一族**（子结构体不在值类型闭包
                #    内）——已在闭包内的结构体其字段**本来就**可枚举 ⇒ 不重复展开。
                hosts = closure_cache.get((typ2, srel))
                if hosts is None:
                    hosts = value_closure({(typ2, srel)})
                    closure_cache[(typ2, srel)] = hosts
                for host in hosts:
                    _v, ind_ro, _rw = child_keys(host[0], host[1])
                    for ctyp, crel in ind_ro:
                        if (ctyp, crel) in enum_set:
                            continue
                        # **rev8（W298b · 缺陷 A ①）**：下沉过滤放宽为**递归**承载
                        # 浮点（与 `carries_floats` **同口径**）——rev6 只认「自己
                        # 带直接 double」的子结构体 ⇒ 浮点**全在值类型嵌套**里的
                        # 子结构体（如 `XnProjectSetup`：18 个 double 全在
                        # `stockFrame`/`stockSize`/`fixtureClearance` 里）**不
                        # 下沉** ⇒ 加上盲区循环的「假定已下沉」⇒ **零覆盖**。
                        if not carries_floats((ctyp, crel)):
                            continue
                        ext_children.add((ctyp, crel))
                        for field in float_fields(structs, (ctyp, crel), 0, "",
                                                 struct_key):
                            add_item(fn, ctyp, field, crel)
    items.sort(key=lambda it: (it["entry"], it["struct"], it["field"]))

    # ── 盲区：浮点承载**不可逐字段枚举**的结构体 ──────────────────────────
    #  A 类「擦除」：含浮点承载、**不可达**、且是**选项结构体**（`*Opts`）⇒
    #     只能经类型擦除路径（`const void*` 形参，如 `XnStrategy_Run`）到达。
    #  B 类「间接」：可直接到达，但浮点**经数组或指针间接**承载
    #     （`double x[6];`、`const T* p;` 指向含浮点的 T）。
    #  C 类「同名歧义」：类型名在多个头定义且被**跨头**引用 ⇒ 静态无法判定
    #     归属 ⇒ 不可逐字段枚举。
    erased: List[str] = []
    for fn, params, rel in decls:
        # 只认**入参方向**的擦除（`const void*`）；`void**` / `const void**` 是出参
        # （**rev2 / D-136**：负向先行 ⇒ `const void**` 不被当成擦除路径）。
        if re.search(r"\bconst\s+void\s*\*(?!\*)", params):
            erased.append(fn)
    erased.sort()
    ambiguous_types: Set[str] = set()
    for fn, in_params, rel in decls_by_entry:
        for typ in in_params:
            if len(by_name.get(typ, [])) > 1 and not resolve(typ, rel):
                ambiguous_types.add(typ)

    # ── **rev8（W298b）**：**形参方向台账**（方向**相对引擎**判）────────────────
    #   out1   = 普通入口的 `T*`（单指针）⇒ 引擎写、调用方读 ⇒ **出方向**
    #   out2   = 普通入口的 `T**`（双指针）⇒ 引擎写 `*out`、调用方读 ⇒ **出方向**
    #   cb_in  = **回调 typedef** 的 `T*` ⇒ 外部写、**引擎读** ⇒ **入方向**
    #   cb_out = **回调 typedef** 的 `const T*` ⇒ **引擎写**、外部读 ⇒ **出方向**
    # ⇒ 四张表服务两件事：① `cb_in` 的类型**进清单**（缺陷 B：回调承载不再
    # 免于审计）；② 其余三张表服务 D 类 `why` 的**方向分述**（缺陷 C）。
    out_payload: Dict[str, List[str]] = {}
    out_payload2: Dict[str, List[str]] = {}
    cb_out: Dict[str, List[str]] = {}
    cb_in: Dict[str, List[str]] = {}
    for fn, params, rel in decls:
        for pm in RE_PARAM_PTR.finditer(params):
            constness, typ, stars = pm.group(1), pm.group(2), pm.group(3)
            if constness:
                continue
            if len(stars) == 1:
                out_payload.setdefault(typ, []).append(fn)
            elif len(stars) == 2:
                out_payload2.setdefault(typ, []).append(fn)
    for fn, params, rel in fnptrs:
        for pm in RE_PARAM_PTR.finditer(params):
            constness, typ, stars = pm.group(1), pm.group(2), pm.group(3)
            if len(stars) != 1:
                continue
            if constness:
                cb_out.setdefault(typ, []).append(fn)
            else:
                cb_in.setdefault(typ, []).append(fn)

    # ── **rev8（W298b · 缺陷 C）**：**父链**（结构体 → 宿主 → …）────────────────
    # 成员形态：值成员 / 只读指针成员 / 可写指针成员 / 只读数组成员 / 可写数组成员
    # ⇒ 用于 D 类 `why` 附「经 `<宿主>.<成员>`（成员形态）⇒ `<宿主>` ⇒ `<入口>`」。
    parents: Dict[Tuple[str, str],
                  List[Tuple[Tuple[str, str], str, str]]] = {}
    for (htyp, hrel), hfields in sorted(structs.items()):
        for fname, ftype, is_ptr, is_array, is_const in hfields:
            if ftype == "double":
                continue
            target = struct_key(ftype, hrel)
            if target is None:
                continue
            if is_ptr:
                kind = "只读指针成员" if is_const else "可写指针成员"
            elif is_array:
                kind = "只读数组成员" if is_const else "可写数组成员"
            else:
                kind = "值成员"
            parents.setdefault(target, []).append(((htyp, hrel), fname, kind))

    # 已**实际产出**逐字段清单项的结构体（⇒ 它的浮点承载**逐字段可见**）。
    item_structs: Set[Tuple[str, str]] = {(it["struct"], it["path"])
                                           for it in items}

    # ── 盲区判定：**两遍**（① 只判「是不是盲区 / 哪一类」；② 再算 `why`）─────
    # ② 里的**父链**要用到 ① 的**全集**（宿主本身也可能是盲区）⇒ 不能边判边写。
    blind_kind: Dict[Tuple[str, str], str] = {}
    blind_note: Dict[Tuple[str, str], str] = {}
    for (typ, srel), sfields in sorted(structs.items()):
        has_double = any(t == "double" for _, t, _, _, _ in sfields)
        if not has_double and not carries_floats((typ, srel)):
            continue
        if typ in ambiguous_types:
            blind_kind[(typ, srel)] = "C"
            blind_note[(typ, srel)] = ("同名结构体被跨头引用 ⇒ 静态无法判定归属，"
                                       "不可逐字段枚举")
            continue
        if (typ, srel) in enum_set:
            arr = [f for f, t, _, a, _c in sfields if t == "double" and a]
            if arr:
                blind_kind[(typ, srel)] = "B"
                blind_note[(typ, srel)] = (
                    f"浮点经数组字段 {'、'.join(arr)} 承载（不可逐字段枚举）")
            continue
        if (typ, srel) in indirect_rw:
            blind_kind[(typ, srel)] = "B"
            blind_note[(typ, srel)] = (
                "浮点经**指针/数组**间接到达，且成员**可写** ⇒ "
                "方向不可静态判定（rev3 口径：出参方向不计入）⇒ "
                "不可逐字段枚举")
            continue
        if (typ, srel) in indirect_ro:
            # **rev8（W298b · 缺陷 A ②）**：**不再「假定已下沉」**——按**实际
            # 产出**判定：真的产出了逐字段项 ⇒ 不是盲区；**没产出**（例如浮点
            # 只经**数组**承载 ⇒ `float_fields` 不收数组）⇒ **落回可见性登记**
            # （D 类）⇒ **保证未来任何同类结构体不再消失**（D-103 盲区必须可见）。
            if (typ, srel) in item_structs:
                continue
            blind_kind[(typ, srel)] = "D"
            blind_note[(typ, srel)] = "ro-only"
            continue
        if typ.endswith("Opts"):
            blind_kind[(typ, srel)] = "A"
            blind_note[(typ, srel)] = (
                "选项结构体但无带类型的指针入参可达 ⇒ 只能经类型擦除路径"
                f"到达（`const void*` 形参入口：{', '.join(erased)}）")
            continue
        # **rev6-B：D 类「工具不可见」**——含 double，却**在任何入口上都枚举不到**
        # （只经**出参方向**出现 ⇒ 按 rev3 口径不是浮点入参 ⇒ **不产生审计
        #   义务**；或**内嵌**在另一个不可见结构体里）⇒ 只作**可见性**登记
        #   （D-103：盲区必须可见），可逐个以**族级登记**关闭。
        blind_kind[(typ, srel)] = "D"
        blind_note[(typ, srel)] = "plain"

    blind_keys_all: Set[Tuple[str, str]] = set(blind_kind)

    def parent_chain(key: Tuple[str, str], max_depth: int = 3):
        """从 `key` 向上找「方向落点」。

        @return (steps, terminal) 或 None：
                steps    = [(宿主键, 字段名, 成员形态), …]（由近及远）
                terminal = ("out", 宿主) / ("cb_out", 宿主) / ("blind", 宿主) /
                           ("item", 宿主)
        """
        seen: Set[Tuple[str, str]] = {key}
        frontier: List[Tuple[Tuple[str, str], list]] = [(key, [])]
        for _ in range(max_depth):
            nxt: List[Tuple[Tuple[str, str], list]] = []
            for cur, steps in frontier:
                for host, fname, kind in parents.get(cur, []):
                    if host in seen:
                        continue
                    st = steps + [(host, fname, kind)]
                    # ⚠️ `out_payload` / `cb_out` 按**类型名**索引，而宿主是
                    # **（名, 头）二元组** ⇒ 比对必须取 `host[0]`。
                    if host[0] in out_payload or host[0] in out_payload2:
                        return (st, ("out", host))
                    if host[0] in cb_out:
                        return (st, ("cb_out", host))
                    if host in blind_keys_all:
                        return (st, ("blind", host))
                    if host in item_structs or host in enum_set:
                        return (st, ("item", host))
                    seen.add(host)
                    nxt.append((host, st))
            if not nxt:
                break
            frontier = nxt
        return None

    def d_why(typ: str, srel: str) -> str:
        """D 类（工具不可见）的**方向**说明（rev8：按方向分述 + 父链）。"""
        tail = ("⇒ 按 rev3 口径（**出方向**不是浮点入参）**不产生审计义务** ⇒ "
                "仅作可见性登记；若发现**判据侧**读点 ⇒ 须以族级登记逐字段记明")
        # ① 直接出参方向（普通入口的**单指针**出参）
        if typ in out_payload:
            names = sorted(set(out_payload[typ]))
            return ("工具在任何入口上都枚举不到它的字段（只经**出参方向**出现："
                    f"{'、'.join(names[:3])} 等）" + tail)
        # ② 直接出参方向（普通入口的**双指针**出参槽 `T**`）
        if typ in out_payload2:
            names = sorted(set(out_payload2[typ]))
            return ("工具在任何入口上都枚举不到它的字段（只经**出参方向**"
                    f"（**双指针**槽 `T**`）出现：{'、'.join(names[:3])} 等）" + tail)
        # ③ **公共函数指针**的**只读**形参（引擎写/外部读 ⇒ 出方向）
        if typ in cb_out:
            names = sorted(set(cb_out[typ]))
            return ("工具在任何入口上都枚举不到它的字段（只经**公共函数指针** "
                    f"`{'、'.join(names)}` 的**只读**形参出现（**引擎写/外部读**"
                    f"＝**出方向**））" + tail)
        # ④ **经父链**到达（rev8 · 缺陷 C：附「宿主 ⇒ 入口」的父链 ⇒ 方向可核）
        ch = parent_chain((typ, srel))
        if ch is not None:
            steps, (tkind, host) = ch
            link = "、".join(f"`{h[0]}.{f}`（{k}）" for (h, f, k) in steps)
            if tkind == "out":
                hn = host[0]
                names = sorted(set(out_payload.get(hn, [])
                                   + out_payload2.get(hn, [])))
                term = (f"`{hn}` 只经**出参方向**出现"
                        f"（{'、'.join(names[:3])} 等）")
            elif tkind == "cb_out":
                hn = host[0]
                names = sorted(set(cb_out.get(hn, [])))
                term = (f"`{hn}` 只经**公共函数指针** `{'、'.join(names)}` 的"
                        "**只读**形参出现（**引擎写/外部读**＝**出方向**）")
            elif tkind == "blind":
                term = f"`{host[0]}` 自身在**盲区清单**里（不可逐字段枚举）"
            else:
                term = (f"`{host[0]}` 已随宿主**逐字段枚举**（rev6 只读路径下沉）"
                        "，但本结构体只经**只读指针成员**到达 ⇒ 不可逐字段枚举")
            return ("工具在任何入口上都枚举不到它的字段（**经父链** "
                    f"{link} ⇒ {term}）" + tail)
        # ⑤ 内嵌载荷（宿主本身也在工具的盲区里 ⇒ 方向不可静态判定）
        return ("工具在任何入口上都枚举不到它的字段（**不出现在任何公共入口的"
                "形参里** ⇒ 内嵌载荷）⇒ 仅作可见性登记；若发现**判据侧**读点"
                "⇒ 须以族级登记逐字段记明")

    blind: List[Dict[str, str]] = []
    for key in sorted(blind_kind):
        typ, srel = key
        kind = blind_kind[key]
        why = blind_note[key]
        if kind == "D":
            why = d_why(typ, srel)
        blind.append({"struct": typ, "path": srel, "kind": kind, "why": why})

    stats = {
        "headers": headers,
        "float_structs": len({t for (t, _r), f in structs.items()
                              if any(ft == "double" for _, ft, _, _, _ in f)}),
        "entries": entry_count,
        "items": len(items),
        "blind": len(blind),
        "conflicts": len(conflicts),
        "aliases": len(alias_map),
        "alias_conflicts": len(alias_conflicts),
        "fnptr_types": len(fnptrs),
        "cb_entries": sum(1 for fn, _p, _r in fnptrs if fn in cb_in),
    }
    return {"items": items, "blind": blind, "conflicts": conflicts,
            "alias_conflicts": alias_conflicts, "stats": stats,
            "ext_children": ext_children}


# ── 审计台账 ──────────────────────────────────────────────────────────────────
def load_ledger(path: Path) -> Tuple[Dict[str, str], Dict[str, str], List[str]]:
    """读审计台账 → (逐条表, 族级表, 坏条目列表)。

    **逐条条目**（7 段）：`STRUCTFLOAT | <入口> | <结构体>.<字段> | <处置> | <理由> |
    <轮次> | <负责人>`（与 `tools/deadopts-bless.txt` 同形：理由/轮次/负责人缺一即
    坏条目——"裸条目进不来"）。

    **族级条目**（5 段）：`STRUCTFLOAT-FAMILY | <结构体[@头路径]> | <理由> | <轮次> |
    <负责人>`——语义见文件头"族级登记"一节。**理由是强制字段**：为空即坏条目
    （拒收）⇒ 防"借族级登记绕过审计"。
    """
    table: Dict[str, str] = {}
    family: Dict[str, str] = {}
    bad: List[str] = []
    if not path.is_file():
        return table, family, bad
    for ln, raw in enumerate(path.read_text(encoding="utf-8").split("\n"), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split("|")]
        if not parts:
            continue
        rule = parts[0]
        if rule == "STRUCTFLOAT-FAMILY":
            if len(parts) != 5:
                bad.append(f"{path.as_posix()}:{ln}: 族级条目缺段（须 5 段）：{s[:60]}")
                continue
            _r, fkey, freason, frnd, fowner = parts
            if not fkey or not freason or not frnd or not fowner:
                bad.append(f"{path.as_posix()}:{ln}: 族级条目缺结构体/**理由**/轮次/负责人"
                           "（理由是强制字段：无理由的族级登记一律拒收）")
                continue
            if fkey in family:
                bad.append(f"{path.as_posix()}:{ln}: 族级键 `{fkey}` 重复登记")
                continue
            family[fkey] = freason
            continue
        if len(parts) != 7:
            bad.append(f"{path.as_posix()}:{ln}: 台账条目缺段（须 7 段）：{s[:60]}")
            continue
        rule, entry, key, disp, reason, rnd, owner = parts
        if rule != "STRUCTFLOAT":
            bad.append(f"{path.as_posix()}:{ln}: 规则号须为 STRUCTFLOAT，实为 `{rule}`")
            continue
        if disp not in DISPOSITIONS:
            bad.append(f"{path.as_posix()}:{ln}: 处置须为 {'/'.join(DISPOSITIONS)}，"
                       f"实为 `{disp}`")
            continue
        if not entry or not key or not reason or not rnd or not owner:
            bad.append(f"{path.as_posix()}:{ln}: 台账条目缺入口/键/理由/轮次/负责人")
            continue
        # **rev4（W240 / P5）**：查表键必须与**写表键同形**（`f"{entry}|{key}"`）。
        # 原实现查的是**裸 `key`**（`结构体.字段`），而写表用的是**双键**
        # （`入口|结构体.字段`）⇒ 两种键**永不相等** ⇒ 查表**恒不命中** ⇒
        # 台账纪律「重复键＝坏条目」**从来没有生效过**（W238 实测：两条完全相同的
        # 登记 ⇒ table 1 条 / bad 0 条 ⇒ 门禁仍绿）。
        # ⇒ 台账条目的身份是**「入口 + 键」双键**（与 rev3 的陈旧判定同一口径：
        # 同一结构体的**另一个**入口还在枚举 ⇒ 不是重复）。
        _dup_key = f"{entry}|{key}"
        if _dup_key in table:
            bad.append(f"{path.as_posix()}:{ln}: 键 `{_dup_key}` 重复登记")
            continue
        table[_dup_key] = disp
    return table, family, bad


# ── 判定 ──────────────────────────────────────────────────────────────────────
def family_covers(family: Dict[str, str], struct: str, path: str) -> bool:
    """族级登记是否覆盖 (结构体, 所在头)。

    族级键 `名@头路径` ⇒ 精确匹配该 (名, 头)；`名`（无 `@`）⇒ 该名下所有头。
    """
    for fkey in family:
        if "@" in fkey:
            fname, fpath = fkey.split("@", 1)
            if fname == struct and fpath == path:
                return True
        elif fkey == struct:
            return True
    return False


def analyze(root: Path, ledger_path: Path) -> Dict[str, object]:
    """主判据：清单与台账求差。返回可 JSON 化的结果字典。

    **三态**：① 逐条已登记 ⇒ 已审计；② 逐条未登记且未被族级覆盖 ⇒ **未审计**（红）；
    ③ 族级登记（**不可枚举**，门禁枚举不到 ⇒ **不判陈旧**）。
    """
    got = collect(root)
    items = got["items"]
    stats = got["stats"]
    ledger, family, bad = load_ledger(ledger_path)
    # **rev3（D-136）：陈旧判定按「入口 + 键」双键**——台账条目的身份就是双键
    # （`table[f"{entry}|{key}"]`）⇒ 只有当**这一对**不再被枚举时，该条目才陈旧。
    # 旧判据只看「结构体.字段」⇒ 同一结构体的**另一个**入口还在枚举 ⇒ 陈旧被
    # 掩盖 ⇒ 已登记的**出参方向假键**（`const T**`）永远清不掉。
    item_pairs = {f"{it['entry']}|{it['key']}" for it in items}
    unaudited = [it for it in items
                  if f"{it['entry']}|{it['key']}" not in ledger
                  and not family_covers(family, it["struct"], it["path"])]
    stale = sorted(k for k in ledger if k not in item_pairs)
    # 盲区：**A/B/C 类**（逐字段枚举做不到 ⇒ 须族级登记否则判红）与
    # **D 类**（工具**完全看不见**的出参/内嵌载荷）分开计数——
    # D 类按 rev3 口径（出参方向**不是**浮点入参）**不产生审计义务** ⇒
    # 只作**可见性**登记（判红 ⇒ 要求审计一批按定义不必审计的结构体）；
    # 但它**必须出现在清单里**（D-103：盲区必须可见）⇒ 可逐个以族级登记关闭。
    blind_judge = [b for b in got["blind"] if b["kind"] != "D"]
    blind_open = [b for b in blind_judge
                  if not family_covers(family, b["struct"], b["path"])]
    blind_done = [b for b in blind_judge
                  if family_covers(family, b["struct"], b["path"])]
    blind_d = [b for b in got["blind"] if b["kind"] == "D"]
    blind_d_done = [b for b in blind_d
                    if family_covers(family, b["struct"], b["path"])]
    blind_d_pending = [b for b in blind_d
                       if not family_covers(family, b["struct"], b["path"])]
    # **族级行可下沉提示**（rev6）：族级登记的结构体现在**已可逐字段枚举**
    # ⇒ 其族级行的「不可逐字段枚举」前提已不成立 ⇒ 提示可下沉为逐字段行
    # （本轮**不批量升级**：族级理由是按**结构体**写的，而清单项按
    #  （入口, 结构体, 字段）⇒ 逐条拆分需按入口重判哪些入口真读 ⇒ 那是**新审计**，
    #  无依据的批量拆分＝凭族级文字臆造逐入口结论＝假绿）。
    ext_children = got.get("ext_children", set())
    family_refinable: List[str] = []
    for fkey in sorted(family):
        if "@" in fkey:
            fname, fpath = fkey.split("@", 1)
            hit = (fname, fpath) in ext_children
        else:
            hit = any(sname == fkey for sname, _p in ext_children)
        if hit:
            family_refinable.append(fkey)
    # ── **rev7**：**族级登记过期**判据（族级行必须绑定到至少一个当前盲区）────
    # 族级登记的**前提** = 「该结构体的浮点承载**不可逐字段枚举**」⇒ 故它必须
    # **绑定到至少一个当前盲区**（`--list` 的 `#BLIND|` 行：**A/B/C/D 四类全含**——
    # D 类「工具完全看不见」的承载**正是**族级登记的关闭方式，W284 的口径）。
    # 绑不到 ⇒ 前提已失效（盲区已关闭 / 已被 rev6 的只读路径**下沉**为逐字段项）
    # ⇒ 族级行已陈旧 ⇒ **判红**（与 `tools/gates/uncovered-files.txt` 的
    # 「**登记条目若已不再未受检（被覆盖了）⇒ 判红（登记过期）**」**同族对称**：
    # 同方向、同措辞族）。⇒ **收紧**：只新增一条判红条件，既有四条口径一字未改。
    blind_keys = {(b["struct"], b["path"]) for b in got["blind"]}
    family_stale: List[str] = []
    for fkey in sorted(family):
        if "@" in fkey:
            fname, fpath = fkey.split("@", 1)
            bound = (fname, fpath) in blind_keys
        else:
            bound = any(sname == fkey for sname, _p in blind_keys)
        if not bound:
            family_stale.append(fkey)
    return {
        "stats": stats,
        "items": items,
        "ledger_size": len(ledger),
        "family_size": len(family),
        "family": family,
        "unaudited": unaudited,
        "stale": stale,
        "blind_open": blind_open,
        "blind_done": blind_done,
        "blind_d": blind_d,
        "blind_d_done": blind_d_done,
        "blind_d_pending": blind_d_pending,
        "family_refinable": family_refinable,
        "family_stale": family_stale,
        "conflicts": got["conflicts"],
        "alias_conflicts": got["alias_conflicts"],
        "ledger_bad": bad,
        "violations": (len(unaudited) + len(stale) + len(bad) + len(blind_open)
                       + len(family_stale)),
    }


def report(res: Dict[str, object], as_json: bool) -> int:
    """打印结果并返回退出码（0 = 全过；1 = 有未审计/盲区/陈旧/坏条目）。"""
    stats = res["stats"]
    unaudited = res["unaudited"]
    stale = res["stale"]
    bad = res["ledger_bad"]
    blind_open = res["blind_open"]
    blind_done = res["blind_done"]
    if as_json:
        print(json.dumps({
            "stats": stats,
            "ledger_size": res["ledger_size"],
            "family_size": res["family_size"],
            "family": res["family"],
            "unaudited": unaudited,
            "stale": stale,
            "family_stale": res.get("family_stale", []),
            "blind_open": blind_open,
            "blind_done": blind_done,
            "conflicts": res["conflicts"],
            "alias_conflicts": res["alias_conflicts"],
            "ledger_bad": bad,
            "violations": res["violations"],
        }, ensure_ascii=False, indent=2, sort_keys=True))
        return 1 if res["violations"] else 0

    print("XN · 结构体承载浮点的入参门禁（第三类浮点入参，D-94）")
    print(f"  扫描面：include/XN/**.h（{stats['headers']} 个公共头）")
    print(f"  含 double 字段的公共结构体：{stats['float_structs']} 个")
    print(f"  类型别名（`typedef A B;`）：{stats['aliases']} 条"
          f"（别名成环/同名歧义 {stats['alias_conflicts']} 条）")
    print(f"  入参方向入口（以该结构体指针入参）：{stats['entries']} 个")
    print(f"  清单条目（入口 × 结构体 × 浮点字段）：{stats['items']} 条")
    print(f"  台账已登记：{res['ledger_size']} 条（逐条）"
          f" + {res['family_size']} 条（族级/不可枚举）")
    if unaudited:
        print(f"  ✗ 未审计条目：{len(unaudited)} 条")
        for it in unaudited:
            print(f"    - {it['entry']} | {it['struct']}.{it['field']}"
                  f"  ({it['path']})")
    else:
        print("  ✓ 未审计条目：0 条")
    if blind_open:
        print(f"  ✗ 盲区结构体（浮点承载**不可逐字段枚举**）：{len(blind_open)} 个")
        for b in blind_open:
            print(f"    - {b['struct']}  [{b['kind']} 类]  ({b['path']})：{b['why']}")
    else:
        print("  ✓ 盲区结构体：0 个")
    if blind_done:
        print(f"  ✓ 已由族级登记覆盖的盲区：{len(blind_done)} 个"
              f"（族级登记数 {res['family_size']} 条）")
        for b in blind_done:
            print(f"    - {b['struct']}  [{b['kind']} 类]  ({b['path']})")
    else:
        print(f"  族级登记数：{res['family_size']} 条")
    blind_d = res.get("blind_d", [])
    blind_d_done = res.get("blind_d_done", [])
    blind_d_pending = res.get("blind_d_pending", [])
    if blind_d:
        print(f"  ⚠ D 类（工具**完全看不见**的浮点承载：出参/内嵌载荷）："
              f"{len(blind_d)} 个（已族级登记 {len(blind_d_done)} 个 / "
              f"待审 {len(blind_d_pending)} 个）")
        print("    ⇒ 按 rev3 口径（出参方向不是浮点入参）**不产生审计义务** ⇒ "
              "不判红；但 D-103 要求**可见** ⇒ 逐个列在下方，可随族级登记关闭")
        for b in blind_d:
            mark = "已登记" if b in blind_d_done else "待审"
            print(f"    - {b['struct']}  [D 类·{mark}]  ({b['path']})")
    if res.get("family_refinable"):
        print(f"  ⚠ 族级登记**已可下沉**（结构体现在可逐字段枚举）："
              f"{len(res['family_refinable'])} 条族级行")
        for fkey in res["family_refinable"]:
            print(f"    - {fkey}")
    if res["conflicts"]:
        print(f"  ⚠ 同名结构体的键歧义：{len(res['conflicts'])} 处"
              f"（同名 + 同名字段 ⇒ 台账键不唯一，需以 `结构体@头` 区分）")
        for c in res["conflicts"]:
            print(f"    - {c['struct']}.{c['field']}  ({c['paths']})")
    if res["alias_conflicts"]:
        print(f"  ⚠ 同名类型别名的歧义：{len(res['alias_conflicts'])} 处"
              f"（同一别名指向不同类型 ⇒ 静态不可判定 ⇒ 不可展开）")
        for c in res["alias_conflicts"]:
            print(f"    - {c}")
    if stale:
        print(f"  ✗ 台账陈旧条目（清单里已不存在）：{len(stale)} 条")
        for key in stale:
            print(f"    - {key}")
    else:
        print("  ✓ 台账陈旧条目：0 条")
    # **rev7**：族级登记**过期**（族级行必须绑定到至少一个当前盲区 ⇒ 否则判红）
    family_stale = res.get("family_stale", [])
    if family_stale:
        print(f"  ✗ 台账族级登记过期（族级行已陈旧：前提「不可逐字段枚举」已不成立）："
              f"{len(family_stale)} 条")
        for fkey in family_stale:
            print(f"    - {fkey}：该结构体当前**不在盲区清单里**"
                  f"（盲区已关闭 / 已被逐字段枚举接管）⇒ 族级登记的前提失效 ⇒ 判红")
    else:
        print("  ✓ 台账族级登记过期：0 条")
    for msg in bad:
        print(f"  ✗ 台账坏条目：{msg}")
    print(f"  待处理合计（未审计 {len(unaudited)} + 盲区 {len(blind_open)}"
          f" + 族级过期 {len(family_stale)}）："
          f"{len(unaudited) + len(blind_open) + len(family_stale)} 条")
    print(f"  合计违规：{res['violations']} 条 ⇒ "
          f"{'红（未审计即红）' if res['violations'] else '绿'}")
    return 1 if res["violations"] else 0


# ── selftest（判据自测：合成正反例，不扫描代码树）────────────────────────────
# 夹具：合成公共头（5 组：别名 / 别名链 / 别名成环 / 基础类型别名 / 结构体定义）
FIX_ALIAS = """typedef struct XnVec3 {
    double x;
    double y;
    double z;
} XnVec3;

typedef XnVec3 XnAlias;

typedef struct XnHolder {
    XnVec3 plain;
    XnAlias aliased;
} XnHolder;

XnStatus XnT1_Take(const XnHolder* holder);
"""

FIX_CHAIN = """typedef XnVec3 XnChainA;
typedef XnChainA XnChainB;

typedef struct XnChainHolder {
    XnChainB v;
} XnChainHolder;

XnStatus XnT2_Take(const XnChainHolder* h);
"""

FIX_CYCLE = """typedef XnCycleB XnCycleA;
typedef XnCycleA XnCycleB;

typedef struct XnCycleHolder {
    XnCycleA v;
    double d;
} XnCycleHolder;

XnStatus XnT3_Take(const XnCycleHolder* h);
"""

FIX_BASE = """typedef int32_t XnCount;

typedef struct XnBaseHolder {
    XnCount n;
    double d;
} XnBaseHolder;

XnStatus XnT4_Take(const XnBaseHolder* h);
"""

FIX_OWN = """typedef struct XnOwn {
    double a;
    double b;
} XnOwn;

typedef struct XnOwnHolder {
    XnOwn o;
} XnOwnHolder;

XnStatus XnT5_Take(const XnOwnHolder* h);
"""

# **rev2（D-136）夹具**：**双指针形参是出参方向** ⇒ 其结构体的浮点承载
# **不得**进清单（被调方写 `*out = …`，不读任何字段）；同入口的**单指针**
# 入参仍须照常展开（不得误伤）。
FIX_DP = """typedef struct XnDpThing {
    double x;
    double y;
} XnDpThing;

typedef struct XnDpHolder {
    double z;
} XnDpHolder;

XnStatus XnT6_Take(const XnDpHolder* h, const XnDpThing** out);
"""


# **rev6 夹具**：只读路径（`const T*` 成员）⇒ 子结构体**下沉**为逐字段清单项；
# 可写路径（`T*` 成员）⇒ 方向不可静态判定 ⇒ **仍归盲区**（真·盲区）。
FIX_INDIR = """typedef struct XnIndChild {
    double a;
    double b;
} XnIndChild;

typedef struct XnIndHost {
    const XnIndChild* child;   /* 只读成员 ⇒ 入参方向 ⇒ 可逐字段枚举 */
    double z;
} XnIndHost;

XnStatus XnT7_Take(const XnIndHost* h);
"""

FIX_NONCONST = """typedef struct XnOutChild {
    double c;
} XnOutChild;

typedef struct XnNcHost {
    XnOutChild* outChild;       /* 可写成员 ⇒ 方向不可判定 ⇒ 仍归盲区 */
} XnNcHost;

XnStatus XnT9_Take(const XnNcHost* h);
"""

# **rev6 夹具**：只经**出参方向**出现的浮点承载结构体 ⇒ 工具枚举不到
# ⇒ 必须**可见**（D 类）⇒ 但按 rev3 口径**不产生审计义务** ⇒ 不判红。
FIX_VIS = """typedef struct XnVisPayload {
    double v;
} XnVisPayload;

XnStatus XnT8_Take(XnHandle h, XnVisPayload* out);
"""


# **rev5（W271）夹具**：台账↔清单**双向比对**用的合成头树。
# 结构体恰含一个 `double` 字段，入口以 `const XnSfHolder*` 入参 ⇒ 清单**恰好 1 条**
# （`XnSf_Take|XnSfHolder.z`）⇒ 台账的三种形态（缺一条 / 多一条 / 齐全）各自
# 命中一个判定分支，互不串味。
FIX_LEDGER = """typedef struct XnSfHolder {
    double z;
} XnSfHolder;

XnStatus XnSf_Take(const XnSfHolder* h);
"""


# **rev7（W295）夹具**：`XnFamOpts` 只经**擦除路径**（`const void*` 形参）到达 ⇒
# **A 类盲区** ⇒ 族级登记绑定到它 ⇒ 合法（**阴性对照**）；`XnSfHolder` 可逐字段
# 枚举（**不在盲区清单里**）⇒ 给它一条族级登记 = **空转** ⇒ 判红（**正例**）。
FIX_FAMILY = """typedef struct XnSfHolder {
    double z;
} XnSfHolder;

typedef struct XnFamOpts {
    double a;
} XnFamOpts;

XnStatus XnSf_Take(const XnSfHolder* h);

XnStatus XnFam_Run(const void* opts);
"""


# **rev7（W295）夹具（并存案例）**：`XnCoBlk` 有**标量** double `a`（可逐字段枚举 ⇒
# 进清单）**与** **数组** double `arr[3]`（**不可**逐字段枚举 ⇒ **B 类盲区**）⇒
# 族级登记（承载数组）＋ 逐字段行（承载标量）**并存** ⇒ 在 rev7 的「族级必须绑定
# 当前盲区」口径下**合法**（族级行仍**绑定**着 B 类盲区 ⇒ 不判过期）。
# ⚠️ **rev6 原夹具**（`XnIndChild`：`const T*` 成员 ⇒ rev6 已下沉为逐字段 ⇒ 该结构体
# **不在**盲区清单里）⇒ 其族级行在 rev7 下**判红**（前提失效）⇒ 与 rev7 的判据
# **不能同时成立** ⇒ 夹具换成**同形的合法并存案例**（B 类盲区 ＋ 逐字段行），
# **判据内容不变**（并存 ⇒ 不判陈旧 · 不判未审计 · 不判族级过期）。
FIX_COEXIST = """typedef struct XnCoBlk {
    double a;
    double arr[3];
} XnCoBlk;

XnStatus XnCo_Take(const XnCoBlk* b);
"""


# **rev8（W298b）夹具 A**：只读路径（`const T*` 成员）下，**浮点全在值类型嵌套
# 里**的子结构体（**自己无直接 double**）⇒ rev6 只下沉「自己带直接 double」的
# ⇒ 这类**既不进清单、也不进盲区清单**（零覆盖）⇒ rev8 必须把它**下沉**。
FIX_NESTED = """typedef struct XnNestVec {
    double x;
    double y;
} XnNestVec;

typedef struct XnNestChild {
    XnNestVec v;
} XnNestChild;

typedef struct XnNestHost {
    const XnNestChild* child;
} XnNestHost;

XnStatus XnTA_Take(const XnNestHost* h);
"""

# **rev8（W298b）夹具 A②**：只读路径下**未产出**逐字段项的子结构体（浮点只经
# **数组**承载 ⇒ `float_fields` 不收数组）⇒ 盲区循环**不得**再「假定它已被
# 下沉」而 `continue` ⇒ 必须**落回 D 类可见性登记**。
FIX_ROARR = """typedef struct XnRoArr {
    double d[3];
} XnRoArr;

typedef struct XnRoHost {
    const XnRoArr* arr;
} XnRoHost;

XnStatus XnTB_Take(const XnRoHost* h);
"""

# **rev8（W298b）夹具 B**：**公共函数指针 typedef** 的形参 ⇒ 方向**相对引擎**：
# `const T*` ＝ 引擎写/外部读 ＝ **出方向**；`T*` ＝ 外部写/引擎读 ＝ **入方向**
# ⇒ `T*` 侧**必须进清单**（产生审计义务），`const T*` 侧**不进清单**。
FIX_CB = """typedef struct XnCbAns {
    double depth;
} XnCbAns;

typedef struct XnCbQ {
    double len;
} XnCbQ;

typedef int32_t (*XnCbFn)(void* ctx, const XnCbQ* q, XnCbAns* ans);
"""

# **rev8（W298b）夹具 C**：D 类 `why` 附**父链**（宿主 ⇒ 入口）⇒ 方向可核。
FIX_PCHAIN = """typedef struct XnPwItem {
    double v;
} XnPwItem;

typedef struct XnPwHost {
    const XnPwItem* item;
} XnPwHost;

XnStatus XnTC_Take(XnPwHost* out);
"""


def _selftest_cli(argv: List[str]) -> int:
    """跑一次**真实 CLI 路径**（`main(argv)`）并吞掉其输出——自测只关心 rc。"""
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf), contextlib.redirect_stderr(buf):
        return main(argv)


def _selftest_cli_text(argv: List[str]) -> Tuple[int, str]:
    """跑一次**真实 CLI 路径**并**同时**返回其打印文本。

    **为何要文本**：判据自测不仅要判 rc，还要判**红项文案**（红项必须**指向那条
    失效的登记**）⇒ 光看 rc 分不出「红了但指错行」与「红了且指对了行」。
    """
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf), contextlib.redirect_stderr(buf):
        rc = main(argv)
    return rc, buf.getvalue()


def selftest() -> int:
    """用合成正反例钉住「类型别名」枚举判据的两侧行为。

    **为何必须内建**：判据被改坏时门禁**不会自己喊疼**——**漏检**（别名不解析 ⇒
    浮点承载不可见 ⇒ D-103 的盲区隐形）与**误检**（基础类型别名被当结构体展开）
    两种失效都表现为"门禁绿"⇒ 无人喊疼。

    **五组正反例**：① 别名字段**应当**进清单；② 别名链**应当**解到最终类型；
    ③ 别名成环**不得**挂死/无限递归（**必须终止**）；④ 基础类型别名**不得**产生
    浮点字段；⑤ **有结构体定义**的 typedef **仍**按结构体展开（不得被误判成别名）。

    **rev4（W240 / P5）追加第 6 组**：台账「重复键＝坏条目」判据。该判据此前是
    **死规则**（查表键与写表键不同形 ⇒ 恒不命中 ⇒ 重复登记**永远不判红**）⇒ 必须
    用合成台账把**两侧**都钉住：⑦ 同入口同键重复 ⇒ **必须**报坏条目；⑧ 不同入口
    同字段 ⇒ **不得**误报。
    """
    bad = 0

    def chk(name: str, cond: bool, detail: str = "") -> None:
        nonlocal bad
        if cond:
            print(f"  selftest OK    {name}")
        else:
            print(f"  selftest FAILED {name}：{detail}")
            bad += 1

    fixtures = {"T1.h": FIX_ALIAS, "T2.h": FIX_CHAIN, "T3.h": FIX_CYCLE,
                "T4.h": FIX_BASE, "T5.h": FIX_OWN, "T6.h": FIX_DP,
                "T7.h": FIX_INDIR, "T8.h": FIX_VIS, "T9.h": FIX_NONCONST,
                # **rev8（W298b）** 夹具：缺陷 A / A② / B / C
                "T10.h": FIX_NESTED, "T11.h": FIX_ROARR, "T12.h": FIX_CB,
                "T13.h": FIX_PCHAIN}
    with tempfile.TemporaryDirectory(prefix="xn_sf_selftest_") as td:
        root = Path(td)
        inc = root / "include" / "XN"
        inc.mkdir(parents=True)
        for name, body in fixtures.items():
            (inc / name).write_text(body, encoding="utf-8")
        # ① 枚举必须**终止**（成环夹具若让递归失控 ⇒ 抛错/超时 ⇒ 判红）
        t0 = time.monotonic()
        try:
            got = collect(root)
        except Exception as exc:                    # 自测要抓**任何**异常（含递归失控）
            print(f"  selftest FAILED 枚举成环夹具未终止：{exc!r}")
            return 1
        elapsed = time.monotonic() - t0
    keys = {f"{it['entry']}|{it['key']}" for it in got["items"]}

    want_alias = {"XnT1_Take|XnHolder.aliased.x", "XnT1_Take|XnHolder.aliased.y",
                  "XnT1_Take|XnHolder.aliased.z"}
    chk("① 别名字段进清单（正例）",
        want_alias <= keys,
        f"缺 {sorted(want_alias - keys)}")
    chk("① 直接名字段仍进清单（正例·未回归）",
        {"XnT1_Take|XnHolder.plain.x", "XnT1_Take|XnHolder.plain.y",
         "XnT1_Take|XnHolder.plain.z"} <= keys,
        "直接名展开被破坏")
    chk("② 别名链解到最终类型（正例）",
        {"XnT2_Take|XnChainHolder.v.x", "XnT2_Take|XnChainHolder.v.y",
         "XnT2_Take|XnChainHolder.v.z"} <= keys,
        "别名链未传递解析")
    chk("③ 别名成环：终止且不展开（反例）",
        elapsed < 10.0
        and not any(k.startswith("XnT3_Take|XnCycleHolder.v.") for k in keys),
        f"成环未终止或仍展开了环上的字段（{elapsed:.3f}s）")
    chk("③ 别名成环：同结构体的直接字段仍在（反例·未回归）",
        "XnT3_Take|XnCycleHolder.d" in keys, "成环夹具把正常字段也吞了")
    chk("④ 基础类型别名不产生浮点字段（反例）",
        "XnT4_Take|XnBaseHolder.d" in keys
        and not any(k.startswith("XnT4_Take|XnBaseHolder.n") for k in keys),
        "基础类型别名被当结构体展开了")
    chk("⑤ 有结构体定义的 typedef 仍按结构体展开（反例）",
        {"XnT5_Take|XnOwnHolder.o.a", "XnT5_Take|XnOwnHolder.o.b"} <= keys,
        "带结构体定义的 typedef 被误判成别名")

    # **rev2（D-136）**：双指针形参是**出参方向** ⇒ 其浮点承载**不得**进清单；
    # 同入口的**单指针**入参**仍须**展开（不得误伤）。
    chk("⑥ 双指针形参（出参方向）不产生浮点键（反例）",
        not any(k.startswith("XnT6_Take|XnDpThing.") for k in keys),
        "出参方向的双指针被当入参枚举")
    chk("⑥ 同入口的单指针入参仍展开（正例·未回归）",
        "XnT6_Take|XnDpHolder.z" in keys,
        "单指针入参被误伤（连带丢了真实审计面）")

    # 别名解析的**单元级**判据：成环 / 自环 / 链超长 ⇒ 不可解析（不得抛错）
    amap = {"A": ("B", "h.h"), "B": ("A", "h.h")}
    chk("③ 别名成环：解析器返回不可解析（反例）",
        resolve_alias("A", amap) is None, "成环未判不可解析")
    chk("③ 别名自环：解析器返回不可解析（反例）",
        resolve_alias("S", {"S": ("S", "h.h")}) is None, "自环未判不可解析")
    chk("② 别名链：解析器逐级传递（正例）",
        resolve_alias("C", {"C": ("D", "h.h"), "D": ("E", "h.h")}) == ("E", "h.h"),
        "别名链未传递到最终类型")

    # ── **rev4（W240 / P5）**：台账「重复键＝坏条目」判据 ──────────────────────
    # 这条判据此前是**死规则**（查表键与写表键不同形 ⇒ 恒不命中 ⇒ 重复登记永远
    # 不会被判红）⇒ 必须钉住**两侧**：
    #   ⑦ **正例**：两条**完全相同**的登记（同入口 + 同键）⇒ **必须**报为坏条目。
    #   ⑧ **阴性对照**：**不同入口** + **同一字段** ⇒ **不得**误报——台账条目的
    #     身份是「入口 + 键」**双键**；真实台账裸键重复 **234** 种、双键重复
    #     **0** 种 ⇒ 若误用裸键判据，真实台账会凭空多出 234 种误报 ⇒ 阴性对照
    #     是**必须**的（否则"把死规则改成另一条错规则"也算通过）。
    with tempfile.TemporaryDirectory(prefix="xn_sf_dup_") as td:
        led = Path(td) / "ledger.txt"
        # ⑦ 正例：同入口 + 同键（处置/理由不同 ⇒ 仍是**重复登记**）
        led.write_text(
            "STRUCTFLOAT | XnT7_Take | XnDupHolder.v.x | GUARD | 理由甲 | W240 | 甲\n"
            "STRUCTFLOAT | XnT7_Take | XnDupHolder.v.x | PRE-EXISTING | 理由乙 | W240 | 乙\n",
            encoding="utf-8")
        t_dup, _f_dup, b_dup = load_ledger(led)
        # ⑧ 阴性对照：不同入口 + 同一字段 ⇒ 两个**不同**的条目
        led.write_text(
            "STRUCTFLOAT | XnT7_Take | XnDupHolder.v.x | GUARD | 理由甲 | W240 | 甲\n"
            "STRUCTFLOAT | XnT8_Take | XnDupHolder.v.x | GUARD | 理由丙 | W240 | 丙\n",
            encoding="utf-8")
        t_two, _f_two, b_two = load_ledger(led)

    chk("⑦ 同入口同键重复登记必须判为坏条目（正例）",
        len(b_dup) == 1 and "重复登记" in b_dup[0] and len(t_dup) == 1,
        f"期望 1 条坏条目 + 保留 1 条登记，实得 bad={len(b_dup)} 条 / table={len(t_dup)} 条"
        f"（坏条目={b_dup}）")
    chk("⑧ 不同入口同字段不得误报（阴性对照）",
        len(b_two) == 0 and len(t_two) == 2,
        f"期望 0 条坏条目 + 2 条登记，实得 bad={len(b_two)} 条 / table={len(t_two)} 条"
        f"（坏条目={b_two}）")

    # ── **rev5（W271）**：台账 ↔ 清单**双向比对**（真实 `analyze()`）──────────
    # 既有 selftest 只调 `collect` / `resolve_alias` / `load_ledger`，**从不调
    # `analyze()`** ⇒「清单有台账无 ⇒ 未审计 ⇒ 红」与「台账有清单无 ⇒ 陈旧 ⇒ 红」
    # 这两条**主判据分支无护栏** ⇒ 比对一旦退化成"什么都不报"，**主判据恒绿且
    # 自测恒绿**（双绿洞）。
    # ⇒ 本组用**三种台账形态**（缺一条 / 多一条 / 齐全）各打一个分支：
    #     ① 台账缺条目 ⇒ 未审计 ⇒ 红（rc=1）；
    #     ② 台账多一条清单没有的 ⇒ 陈旧 ⇒ 红（rc=1）；
    #     ③ 台账齐全 ⇒ 绿（rc=0）。
    # **阴性对照**：③ 保证"判红"不是无脑判红（不是任何输入都红）。
    with tempfile.TemporaryDirectory(prefix="xn_sf_analyze_") as td:
        a_root = Path(td) / "tree"
        a_inc = a_root / "include" / "XN"
        a_inc.mkdir(parents=True)
        (a_inc / "T.h").write_text(FIX_LEDGER, encoding="utf-8")
        a_led = Path(td) / "ledger.txt"
        a_argv = ["--root", str(a_root), "--ledger", str(a_led)]
        good_line = ("STRUCTFLOAT | XnSf_Take | XnSfHolder.z | GUARD | "
                     "理由 | W271 | 甲\n")
        stale_line = ("STRUCTFLOAT | XnSf_Take | XnSfHolder.ghost | GUARD | "
                      "理由 | W271 | 甲\n")

        # ① 台账缺条目 ⇒ 清单有台账无 ⇒ 未审计 ⇒ 红
        a_led.write_text("", encoding="utf-8")
        res_miss = analyze(a_root, a_led)
        rc_miss = _selftest_cli(a_argv)
        # ② 台账多一条（清单里没有）⇒ 陈旧 ⇒ 红
        a_led.write_text(good_line + stale_line, encoding="utf-8")
        res_stale = analyze(a_root, a_led)
        rc_stale = _selftest_cli(a_argv)
        # ③ 台账齐全 ⇒ 绿
        a_led.write_text(good_line, encoding="utf-8")
        res_ok = analyze(a_root, a_led)
        rc_ok = _selftest_cli(a_argv)

    chk("⑨ 台账缺条目 ⇒ 报未审计（正例）",
        {f"{it['entry']}|{it['key']}" for it in res_miss["unaudited"]}
        == {"XnSf_Take|XnSfHolder.z"},
        f"实得未审计 {[it['key'] for it in res_miss['unaudited']]}")
    chk("⑨ 台账缺条目 ⇒ 判红 rc=1（正例）",
        rc_miss == 1, f"实得 rc={rc_miss}")
    chk("⑨ 台账多一条 ⇒ 报陈旧（正例）",
        res_stale["stale"] == ["XnSf_Take|XnSfHolder.ghost"]
        and not res_stale["unaudited"],
        f"实得 stale={res_stale['stale']} / "
        f"unaudited={[it['key'] for it in res_stale['unaudited']]}")
    chk("⑨ 台账多一条 ⇒ 判红 rc=1（正例）",
        rc_stale == 1, f"实得 rc={rc_stale}")
    chk("⑨ 台账齐全 ⇒ 无未审计无陈旧（阴性对照）",
        not res_ok["unaudited"] and not res_ok["stale"]
        and res_ok["violations"] == 0,
        f"实得 unaudited={len(res_ok['unaudited'])} / "
        f"stale={res_ok['stale']} / violations={res_ok['violations']}")
    chk("⑨ 台账齐全 ⇒ 判绿 rc=0（阴性对照）",
        rc_ok == 0, f"实得 rc={rc_ok}")

    # ── **rev6**：只读路径下沉 ＋ 真·盲区仍报盲区 ＋ D 类可见 ──────────────
    # **为什么必须内建**：rev6 把「经结构体成员指针间接到达」的浮点承载**下沉**
    # 为逐字段清单项 ⇒ 若下沉范围失控，**真·盲区**（工具完全看不到的结构体）
    # 会被错误地变成"可枚举" ⇒ 盲区机制形同虚设（D-103）⇒ 必须用合成正反例
    # 把两侧钉住：**只读路径**下沉、**可写路径**不下沉且仍报盲区。
    chk("⑩ const 成员指针 ⇒ 子结构体字段下沉进清单（正例）",
        {"XnT7_Take|XnIndChild.a", "XnT7_Take|XnIndChild.b",
         "XnT7_Take|XnIndHost.z"} <= keys,
        "只读路径未下沉（缺 "
        f"{sorted({'XnT7_Take|XnIndChild.a', 'XnT7_Take|XnIndChild.b', 'XnT7_Take|XnIndHost.z'} - keys)}）")
    chk("⑪ 非 const 成员指针 ⇒ 不下沉（反例）",
        not any(k.startswith("XnT9_Take|XnOutChild.") for k in keys),
        "可写路径被当只读路径下沉（方向不可判定却进了清单）")
    chk("⑪ 真·盲区仍报盲区、不报可枚举（反例）",
        any(b["struct"] == "XnOutChild" and b["kind"] == "B"
            for b in got["blind"]),
        "可写路径的结构体不再报盲区（盲区机制被 rev6 掏空）")
    chk("⑫ 出参方向载荷不可枚举（反例）",
        not any(k.startswith("XnT8_Take|XnVisPayload.") for k in keys),
        "出参方向载荷被枚举（rev3 口径：出参不是入参）")
    chk("⑫ 出参方向载荷出现在盲区清单里（正例·可见性）",
        any(b["struct"] == "XnVisPayload" and b["kind"] == "D"
            for b in got["blind"]),
        "D 类（工具不可见）未出现在盲区清单 ⇒ D-103 盲区必须可见被破坏")

    # ⑬ D 类**可见但不判红**（rev3 口径：出参方向不产生审计义务）
    with tempfile.TemporaryDirectory(prefix="xn_sf_d_") as td:
        d_root = Path(td) / "tree"
        d_inc = d_root / "include" / "XN"
        d_inc.mkdir(parents=True)
        (d_inc / "T8.h").write_text(FIX_VIS, encoding="utf-8")
        d_led = Path(td) / "ledger.txt"
        d_led.write_text("", encoding="utf-8")
        res_d = analyze(d_root, d_led)
        rc_d = _selftest_cli(["--root", str(d_root), "--ledger", str(d_led)])
    chk("⑬ D 类可见但不判红（正例）",
        rc_d == 0 and not res_d["violations"] and not res_d["blind_open"],
        f"实得 rc={rc_d} / violations={res_d['violations']} / "
        f"blind_open={len(res_d['blind_open'])}")
    chk("⑬ D 类列入待审（可见性·正例）",
        [b["struct"] for b in res_d["blind_d_pending"]] == ["XnVisPayload"],
        f"实得待审 {[b['struct'] for b in res_d['blind_d_pending']]}")

    # ⑭ **族级行 ＋ 逐字段行并存 = 合法**（rev6 选定的族级行处置方式）：
    #    族级行是「已整体审计」，逐字段行是同一条审计的**逐字段细化** ⇒
    #    二者并存**既不判陈旧**（逐字段键在清单里）**也不判未审计**
    #    （族级行覆盖其余字段）；**rev7 追加**：族级行仍**绑定**着 B 类盲区 ⇒
    #    **也不判族级过期**。
    with tempfile.TemporaryDirectory(prefix="xn_sf_co_") as td:
        c_root = Path(td) / "tree"
        c_inc = c_root / "include" / "XN"
        c_inc.mkdir(parents=True)
        (c_inc / "TC.h").write_text(FIX_COEXIST, encoding="utf-8")
        c_led = Path(td) / "ledger.txt"
        c_led.write_text(
            "STRUCTFLOAT-FAMILY | XnCoBlk@include/XN/TC.h | 数组承载 ⇒ B 类盲区理由 | W295 | 组\n"
            "STRUCTFLOAT | XnCo_Take | XnCoBlk.a | PRE-EXISTING | 理由 | W295 | 组\n",
            encoding="utf-8")
        res_co = analyze(c_root, c_led)
        rc_co = _selftest_cli(["--root", str(c_root), "--ledger", str(c_led)])
    chk("⑭ 族级行 ＋ 逐字段行并存 ⇒ 合法（不判陈旧·不判未审计·不判族级过期）",
        rc_co == 0 and not res_co["stale"] and not res_co["unaudited"]
        and not res_co["family_stale"],
        f"实得 rc={rc_co} / stale={res_co['stale']} / "
        f"unaudited={len(res_co['unaudited'])} / "
        f"family_stale={res_co['family_stale']}")

    # ── **rev7（W295）**：**族级登记过期**判据 ────────────────────────────────
    # 这条判据此前**根本不存在** ⇒ 空转族级行（它声称的盲区**已经不存在**）**永远
    # 不会被任何门禁发现** ⇒ 它会**长期留在台账里冒充覆盖**（W289 实测：族级 38 条
    # 里 **13 条**完全空转）⇒ 必须在合成台账上把**两侧**都钉住：
    #   ⑮ **正例**：给一个**可逐字段枚举**（⇒ **不在**盲区清单里）的结构体加族级
    #      登记 ⇒ **必须**判红，且**红项指向该行**；
    #   ⑯ **阴性对照**：族级行正常绑定**当前盲区** ⇒ **不得**判红（否则「把判据
    #      写成无脑判红」也能通过）。
    with tempfile.TemporaryDirectory(prefix="xn_sf_fam_") as td:
        f_root = Path(td) / "tree"
        f_inc = f_root / "include" / "XN"
        f_inc.mkdir(parents=True)
        (f_inc / "TF.h").write_text(FIX_FAMILY, encoding="utf-8")
        f_led = Path(td) / "ledger.txt"
        f_argv = ["--root", str(f_root), "--ledger", str(f_led)]
        f_base = "STRUCTFLOAT | XnSf_Take | XnSfHolder.z | GUARD | 理由 | W295 | 组\n"
        f_bound = ("STRUCTFLOAT-FAMILY | XnFamOpts@include/XN/TF.h | "
                   "A 类盲区（擦除路径）理由 | W295 | 组\n")
        f_idle = ("STRUCTFLOAT-FAMILY | XnSfHolder@include/XN/TF.h | "
                  "空转理由（该结构体可逐字段枚举 ⇒ 不是盲区） | W295 | 组\n")
        # ⑯ 阴性对照：族级行绑定**当前盲区**（`XnFamOpts` = A 类）⇒ 绿
        f_led.write_text(f_base + f_bound, encoding="utf-8")
        res_fam_ok = analyze(f_root, f_led)
        rc_fam_ok = _selftest_cli(f_argv)
        # ⑮ 正例：**空转**族级登记（`XnSfHolder` 可逐字段枚举 ⇒ 不在盲区清单里）⇒ 红
        f_led.write_text(f_base + f_bound + f_idle, encoding="utf-8")
        res_fam_bad = analyze(f_root, f_led)
        rc_fam_bad, fam_bad_text = _selftest_cli_text(f_argv)

    chk("⑯ 族级行绑定当前盲区 ⇒ 不判红（阴性对照）",
        rc_fam_ok == 0 and not res_fam_ok["family_stale"]
        and res_fam_ok["violations"] == 0,
        f"实得 rc={rc_fam_ok} / family_stale={res_fam_ok['family_stale']} / "
        f"violations={res_fam_ok['violations']}")
    chk("⑮ 空转族级登记 ⇒ 判红（正例）",
        rc_fam_bad == 1
        and res_fam_bad["family_stale"] == ["XnSfHolder@include/XN/TF.h"],
        f"实得 rc={rc_fam_bad} / family_stale={res_fam_bad['family_stale']}")
    chk("⑮ 空转族级登记 ⇒ 红项指向该行（正例）",
        "XnSfHolder@include/XN/TF.h" in fam_bad_text
        and "族级登记过期" in fam_bad_text,
        f"红项未指向该族级行 / 无「族级登记过期」字样：{fam_bad_text[-300:]}")

    # ── **rev8（W298b）**：缺陷 A / B / C 的**两侧**判据 ──────────────────────
    # **为什么必须内建**：rev7 之前的三处缺口（只读路径的**值类型嵌套**承载
    # **零覆盖** / 回调 typedef 的形参**被跳过** / D 类 `why` **不可核**）**全
    # 部表现为"门禁绿"** ⇒ 无人喊疼 ⇒ 必须用合成正反例把两侧钉住。
    #
    # **缺陷 A ①**：只读路径下「浮点全在**值类型嵌套**里」的子结构体（**自己
    #   无直接 double**）⇒ 必须**下沉**为逐字段清单项（rev6 只认「自己带直接
    #   double」⇒ 这类**既不在清单、也不在盲区清单** ⇒ **零覆盖**）。
    want_nested = {"XnTA_Take|XnNestChild.v.x", "XnTA_Take|XnNestChild.v.y"}
    chk("⑰ 只读路径 + 值类型嵌套承载 ⇒ 下沉为逐字段项（正例·缺陷 A）",
        want_nested <= keys,
        f"值类型嵌套承载的只读子结构体未下沉（缺 {sorted(want_nested - keys)}）")
    # **缺陷 A ②**：只读路径下**未产出**逐字段项（浮点只经**数组**承载）⇒ 落回
    #   **D 类可见性登记**（不再被「假定已下沉」而**静默消失**）。
    chk("⑱ 只读路径但未产出逐字段项 ⇒ 落回 D 类可见（正例·缺陷 A②）",
        not any(k.startswith("XnTB_Take|XnRoArr.") for k in keys)
        and any(b["struct"] == "XnRoArr" and b["kind"] == "D"
                for b in got["blind"]),
        "只含数组承载的只读子结构体既没进清单、也不在盲区清单（静默消失）")
    # **缺陷 B**：回调 typedef 的 `T*` 形参 ⇒ **入方向** ⇒ 进清单（**产生**审计
    #   义务）；`const T*` 形参 ⇒ **出方向** ⇒ 不进清单（否则＝过度校验）。
    chk("⑲ 回调 typedef 的非 const 形参 ⇒ 入方向 ⇒ 进清单（正例·缺陷 B）",
        "XnCbFn|XnCbAns.depth" in keys,
        "回调的答案缓冲未被枚举（缺陷 B 未修）")
    chk("⑳ 回调 typedef 的 const 形参 ⇒ 出方向 ⇒ 不进清单（反例·缺陷 B）",
        not any(k.startswith("XnCbFn|XnCbQ.") for k in keys),
        "回调的只读请求被误判成入方向（⇒ 过度校验）")
    chk("⑳ 回调只读形参的 D 类 why 按方向分述（正例·缺陷 B/C）",
        any(b["struct"] == "XnCbQ" and b["kind"] == "D"
            and "公共函数指针" in b["why"] and "引擎写/外部读" in b["why"]
            for b in got["blind"]),
        "回调只读形参的 D 类 why 未按方向分述")
    # **缺陷 C**：D 类 `why` 附「经父链 ⇒ 宿主 ⇒ 入口」⇒ 方向可核。
    chk("㉑ D 类 why 附父链（宿主 ⇒ 入口）（正例·缺陷 C）",
        any(b["struct"] == "XnPwItem" and b["kind"] == "D"
            and "经父链" in b["why"] and "XnPwHost" in b["why"]
            and "XnTC_Take" in b["why"]
            for b in got["blind"]),
        "D 类 why 未附父链（或父链未指向入口）")
    # **㉒ 反向对照**：rev8 下沉出的逐字段项在**空台账**下 ⇒ **判红** ⇒ 证明
    #   修的是「**看见**」而不是「**放过**」（阴性对照：既不放过真缺失，也不
    #   凭空放过无守卫项）。
    with tempfile.TemporaryDirectory(prefix="xn_sf_rev8_") as td:
        r8_root = Path(td) / "tree"
        r8_inc = r8_root / "include" / "XN"
        r8_inc.mkdir(parents=True)
        (r8_inc / "T10.h").write_text(FIX_NESTED, encoding="utf-8")
        r8_led = Path(td) / "ledger.txt"
        r8_led.write_text("", encoding="utf-8")
        res_r8 = analyze(r8_root, r8_led)
        rc_r8 = _selftest_cli(["--root", str(r8_root), "--ledger", str(r8_led)])
    chk("㉒ rev8 下沉出的逐字段项在空台账下 ⇒ 判红（反向对照）",
        rc_r8 == 1
        and {f"{it['entry']}|{it['key']}" for it in res_r8["unaudited"]}
        == want_nested,
        f"实得 rc={rc_r8} / unaudited="
        f"{[it['key'] for it in res_r8['unaudited']]}")

    if bad:
        print(f"selftest FAILED: {bad} 项失败")
        return 1
    print(f"selftest OK: 类型别名判据 5 组正反例 + 3 项解析器判据"
          f" + 台账重复键判据 2 项 + 台账↔清单双向比对判据 6 项"
          f"（未审计/陈旧/齐全三态）+ rev6 只读路径下沉/真盲区仍报盲区/"
          f"D 类可见不判红/族级与逐字段并存 5 项"
          f" + rev7 族级登记过期判据 3 项（空转判红/红项指向该行/绑定盲区不红）"
          f" + rev8 缺陷 A/A②/B/C 判据 6 项（值类型嵌套承载下沉/未产出则落回 D 类/"
          f"回调入方向进清单/回调出方向不进清单/D 类按方向分述/D 类附父链）"
          f" + rev8 反向对照 1 项（下沉项在空台账下判红）"
          f" 全部命中预期"
          f"（成环夹具枚举耗时 {elapsed:.3f}s）")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="第三类浮点入参门禁：结构体指针承载的浮点字段必须被审计并登记")
    ap.add_argument("--root", default=str(ROOT), help="源码根（默认仓库根）")
    ap.add_argument("--ledger", default=None,
                    help="审计台账路径（默认 <root>/tools/structfloat-audit.txt）")
    ap.add_argument("--list", action="store_true",
                    help="只打印清单（不判定）——用于抄台账的键")
    ap.add_argument("--json", action="store_true", help="以 JSON 输出结果")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑类型别名判据自测（合成正反例），不扫描代码树")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    root = Path(args.root).resolve()
    if not (root / "include" / "XN").is_dir():
        print(f"ERROR: 在 {root} 下找不到 include/XN（源码根不对？）", file=sys.stderr)
        return 2
    ledger_path = (Path(args.ledger) if args.ledger
                   else root / "tools" / "structfloat-audit.txt")

    if args.list:
        got = collect(root)
        for it in got["items"]:
            print(f"{it['entry']}|{it['struct']}.{it['field']}|{it['path']}")
        for b in got["blind"]:
            print(f"#BLIND|{b['struct']}@{b['path']}|{b['kind']} 类|{b['why']}")
        print(f"# 清单 {got['stats']['items']} 条"
              f"（{got['stats']['entries']} 个入参方向入口）；"
              f"盲区 {got['stats']['blind']} 个", file=sys.stderr)
        return 0

    res = analyze(root, ledger_path)
    return report(res, args.json)


if __name__ == "__main__":
    sys.exit(main())
