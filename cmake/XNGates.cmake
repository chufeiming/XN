# XN 门禁注册（G1–G8 + 幽灵 API + 死选项 + 契约交叉校验）
#
# 设计纪律：
#  ① 门禁脚本与构建**解耦**——既注册为 ctest 项（`ctest --preset dev` 一把跑全），
#     也可被 CI 独立调用（便于分流 job 与重试）。
#  ② 门禁**先于**测试注册：ctest 按注册顺序执行，结构性问题应当先于功能失败
#     暴露，否则会淹没在几十条功能失败里，浪费定位时间。
#  ③ 任何"因为环境不具备而跳过"必须**显式 SKIPPED(非零)**，绝不静默通过
#     （XK 的 G7 曾长期假绿，根因是 if(TARGET) 恒假；01 篇 §2 已定为纪律）。
#  ④ 存量豁免一律走台账文件（如 tools/lint-bless.txt），带编号与清偿计划；
#     台账只允许"核销旧项"，不允许"新增豁免"绕过门禁。
#
# 变更:
#  2026-10-21  rev1  （W136 / D-169 ④）**本文件首次登记修订记录**。
#      新增「GC 契约交叉校验」
#      两项门禁：`contract_check`（主判据）与 `contract_check_selftest`（鉴别力护栏）。
#      背景：`tools/contract_check.py`（W132 修好判据）此前**未注册**为门禁 ⇒ 它的判据
#      缺陷（符号表只收公共头 ⇒ 把 CMake 变量 / 包含守卫 / 测试宏 / 字符串哨兵 /
#      文件内私有符号 / 历史名全判成"未定义"，共 24 项假阳性）长期无人管 ⇒ 缺陷不可见。
#      ⇒ 注册为门禁 ⇒ 缺陷**以后能被看见**（判据退化即门禁红）。
#      ⚠️ **刻意不设"基线文件存在才注册"的条件**（与 G5 的 `xn_gate_abi` 不同）：本工具
#      **没有基线文件**，判据是"引用了不存在的符号"这一**绝对**判据 ⇒ 若套用
#      "文件不存在就不注册"的写法 ⇒ 工具被删/被挪走时门禁会**静默消失**（D-161 ② 的坑：
#      **门禁"不见了"比"门禁红了"更危险**）⇒ ⇒ **直接注册**（工具缺失时
#      `xn_add_gate` 的 `NOT EXISTS` 分支会如实登记为"待实现"并打印，不静默）。
#      ⚠️ 两项**都**必须失败即红：主判据红 = 契约里有悬挂引用；自测红 = 判据本身退化了
#      （判据失灵时主判据的"绿"毫无意义）⇒ 二者缺一不可。
#
# 2026-10-22  rev2  （D-229 / W225）**新增「GD 结构体承载浮点的入参审计」两项门禁**
#      `structfloat`（主判据）与 `structfloat_selftest`（鉴别力护栏）。
#      背景：浮点入参**藏在结构体指针里**时，按入口签名枚举 "double token" 的那类审计
#      （W45 的 31 条名单）**根本覆盖不到** ⇒ 这一类必须有独立门禁（D-94 ③）。
#      判据＝「台账式」：枚举出的 (入口, 结构体, 浮点字段) 三元组清单 vs 审计台账
#      `tools/structfloat-audit.txt` ⇒ **清单有、台账无 ⇒ 未审计 ⇒ 判红**；
#      **台账有、清单无 ⇒ 陈旧条目 ⇒ 判红**（台账只减不增，防假绿）。
#      ★ **接线的前置条件（D-94 ③ 原文）**：「**清零到 0 时才把门禁接进本文件**」。
#        D-143 记的「清零」达成于 2026-10-20，但**接线从未执行** ⇒ 缺口静默存在：
#        清单从 1053 涨到 1088、入口从 146 涨到 157，**W153 新增入口当天就把门禁重新
#        弄红而无人知晓**。2026-10-22 W225 补齐最后 2 条（`XnMachine_SetOverride` 的
#        两个倍率字段，处置 `PRE-EXISTING`，实现早已有守卫）⇒ **未审计 0 条** ⇒
#        **前置条件首次满足 ⇒ 本波起它第一次成为机器检查**。
#      ★ 为什么也注册**自测项**：与 `contract_check` 同理 —— 只注册主判据的话，判据一旦
#        退化成"什么都不报"，主判据恒绿 ⇒ 门禁**假绿** ⇒ 两项缺一不可。
#      ★ 与 `contract_check` 同样的登记方式：**不设"台账文件存在才注册"的条件**
#        （门禁"不见了"比"门禁红了"更危险，D-161 ②）⇒ 直接注册。
#
# 2026-10-23  rev3  （W240 / D-243）**新增 10 个门禁块** ＋ **注册表自检** ＋ **输出基线**。
#      ① **十工具自测全部接线**（8 块）：此前 10 个工具里只有 contract_check 与
#         structfloat 的自测进了 ctest ⇒ 另 8 台工具的**判据退化完全不可见** ⇒
#         而「判据退化 ⇒ 主判据恒绿 ⇒ 门禁假绿」正是 D-169 ④ 当初修 contract_check
#         的**全部动机** ⇒ 同样的洞在另外 8 个工具上原样开着 ⇒ ⇒ 本波把它们全部接线。
#         ⚠️ **benchgate 没有 `--root` 参数**（实测带上 ⇒ argparse 报错 rc=2 ⇒ 该项恒红）
#           ⇒ 该块**只传 `--selftest`**。
#         ⚠️ **abi 的 `--root` 取 `include/XN`**（与主判据一致）。
#      ② **GE 门禁注册表自检**（1 块，`tools/gates/gatereg.py`）：把本文件的
#         `xn_add_gate(` 块与冻结清单 `tools/gates/gatereg-expect.txt` **双向逐项比对**
#         ⇒ 「门禁不见了」与「未登记的门禁」**都判红**；并核对每个 SCRIPT 与每个
#         基线文件**存在** ⇒ ⇒ 堵住台账 6520「**门禁『不见了』比『门禁红了』更危险**」
#         这条**至今纯人工**的纪律。★ **本块自身也登记在清单里** ⇒ 自洽。
#      ③ **GF 输出产物逐字节基线**（1 块，`tools/gates/output_baseline.py`）：
#         把「demo stdout 逐字节不变」这类断言（台账里出现 118 次、此前**无任何
#         机器检查**）接上机器检查 ⇒ 归一化 5 条（N1 CRLF→LF／N2 仓库根→`<ROOT>`／
#         N3 构建目录→`<BUILD>`／N4 ISO 时间戳→`<TS>`／N5 日期→`<DATE>`）后取 sha256
#         与冻结基线 `tools/gates/output-baseline.txt` 比对；**非确定性 ⇒ 判红**。
#         ★ 与 `CMakeLists.txt` 里「demo 不进任何门禁」的旧决策**抵触** ⇒ 负责人已裁定
#         **允许注册**（理由：该旧决策的理由是「demo 是活证据、不是量具」；而本波给出了
#         归一化规则 ＋ 冻结基线 ＋ 非确定性自检 ⇒ demo **已经是可比的确定性产物** ⇒
#         旧理由不再成立）⇒ **原决策文本在 `CMakeLists.txt` 处按「订正」形式保留作考古线索**。
#         ★ **纪律**：demo 输出**故意变更**时，必须**在同一个提交里**重拍基线
#         （`tools/gates/output-baseline.txt` 随行为变更一起提交）⇒ ⇒ 变更因此变成
#         **显式的**，而不是静默的 ⇒ **不得**先改行为、事后补基线。
#
# 2026-10-23  rev4  （W256）**输出基线门禁**新增 **XK=ON 构型档** ＋ **自测项**。
#      背景：rev3 的基线采自 **XK=OFF** 构型 ⇒ 而 `XN_WITH_XK=ON` 的构型里 demo
#      **真的**跑起毛坯实体/残料模型/材料核算/过切校核 ⇒ stdout **合法地**多出
#      内容 ⇒ 拿同一份基线去比 ⇒ **假红**（实测：仅 `demo_stdout` 漂移，3 个 NC
#      产物逐字节相符 ⇒ 可见差异只来自**构型**，不是行为回归）。
#      ⇒ 本次**不是**把门禁调绿，而是**补上一个构型档位**：
#        ① **基线分档**：`output-baseline.txt`（XK=OFF，**逐字节不动**）／
#           `output-baseline-xk-on.txt`（XK=ON，**机器采集**，条目「理由」段登记
#           采基线时的 XK 版本与 commit id ⇒ 日后可判断漂移来源）。
#        ② **构型由构建系统显式传入**（`--config xk-on|xk-off`，取 `XN_WITH_XK`
#           的实际取值）⇒ 门禁**不许猜**（猜 = 拿错基线比）。
#        ③ **构型自检**（工具内）：用 demo stdout 的 **XK=OFF 真标记**
#           （`几何内核未接入（XK=OFF）`，由 `XnStock_Build` 返回
#           `XN_NOT_IMPLEMENTED` 时**运行时**打印 ⇒ 真标记，非编译期开关）
#           核对二进制的**实际**构型 ⇒ 与 `--config` 声明不符 ⇒ **判红**
#           ⇒ 挡住「XK=ON 的二进制去比 XK=OFF 的基线」这类假红/假绿。
#        ④ **新增自测项** `xn_gate_output_baseline_selftest`：与 `contract_check` /
#           `structfloat` 同理——只注册主判据的话，判据一旦退化成「什么都不报」，
#           主判据恒绿 ⇒ 门禁**假绿** ⇒ 两项缺一不可。自测含**三条阳性对照注入**
#           （篡改基线 sha256／构型错配／demo 不产 NC），每条都要求
#           「注入前绿 → 注入后红 → 复原后绿」。
#      ⚠️ **不新增归一化规则**（N1..N5 不变）：demo stdout **不含** XK 版本号
#         （实测 `grep XK` 只命中固定文案）⇒ 构型差异**不靠归一化掩盖**，而是
#         **分档登记** ⇒ 构型覆盖披露不失效。
#
# 2026-10-23  rev5  （W285）**新增「GJ 台账引用体检门禁」两项门禁** ＋ **两档退出码**。
#      背景：台账里的「文件:行号」引用会随代码演进而**静默失效**（读者按台账去
#      翻代码，翻到的是别的东西，**没有任何报错**）⇒ `tools/ledger_refs.py`
#      （W264）此前只是「报告漂移」的报告器，**未接成门禁** ⇒ 失效引用**无人管**。
#      语义＝**「存量基线 ＋ strict」**：台账现存 **56 处 / 去重 27 条**失效引用
#      ⇒ 直接判红等于**当天即红** ⇒ 故引入**门禁基线**
#      `docs/LEDGER/ledger-refs-baseline.txt`（**工具自举生成**，不得手写）：
#      基线内的存量失效**不判红但要打印**（让人知道还欠多少），**新增**失效
#      ⇒ **判红（rc=1）且点名**（定位串 ＋ 台账行号）。
#      ★ **两档退出码**：`rc=1`＝产品缺陷（新增失效 / 基线过期 / 基线格式问题）；
#        `rc=3`＝环境或前置未就绪（**基线缺失** / 台账缺失）⇒ 本块配
#        `SKIP_RETURN_CODE 3` ⇒ ctest 侧显示为 **SKIPPED（非零）** ⇒ **绝不静默
#        假绿**（纪律③：`cmake/XNGates.cmake:8-9`）。
#        ⚠️ 基线缺失**另有**一道硬门禁：`tools/gates/gatereg.py` 判据⑤核对
#        `tools/gates/gatereg-expect.txt` 登记的 BASELINE 文件**存在** ⇒ 同一
#        缺失在**注册表自检**那里是**硬红** ⇒ 两层互补，不会只靠 SKIP 放行。
#      ★ **无条件注册**（**刻意**不设「基线存在才注册」的条件）：门禁「不见了」
#        比「门禁红了」更危险（台账 6520 / D-161 ②）⇒ 基线缺失时门禁**仍注册**，
#        以 rc=3 显式 SKIPPED 暴露，而不是静默消失。
#      ★ **自测项**：与 `contract_check` / `structfloat` 同理 ⇒ 只注册主判据的话，
#        判据一旦退化成「什么都不报」，主判据恒绿 ⇒ 门禁**假绿** ⇒ 二者缺一不可。
#
# 2026-10-23  rev6  （W300）**新增「GK 契约枚举/结构体覆盖门禁」两项门禁**
#      ＋ **SCRIPT 解析放宽（仓库根相对路径）**。
#      背景：`tests/Contract/scan_enums.py` 扫描公共头 `include/XN` 的全部枚举与
#      带布局结构体，与契约测试登记表 `tests/Contract/EnumRegistry.h` 机械求差
#      （**枚举即 ABI，漏一个即未冻结**）⇒ 但它此前**不在 CTest 里**（有判据、无门禁）
#      ⇒ 且它的默认档是**信息性**的（列明细、不判红）⇒ 「**永远红的审计器＝没有牙齿**」
#      与「**永远绿的审计器＝没有牙齿**」同型 ⇒ 组员已给它补了门禁档
#      （`--gate --gate-baseline`：只对**新增**漏登记判红；rc=1 缺陷 / rc=3 环境），
#      本波把它**接成 ctest 门禁** ⇒ 从此「新增枚举/结构体漏登记 ⇒ 门禁红」。
#      ★ **为什么 SCRIPT 解析要放宽**：本文件的注册辅助函数此前把脚本路径钉死在
#        `tools/` 下 ⇒ 而本工具住在 `tests/Contract/`（它的**主题**就是契约测试层）
#        ⇒ 两条路：① 把它搬进 `tools/`；② 让注册函数支持**仓库根相对路径**。
#        ★ 选 ②，理由是**搬家的代价被低估**：① 会把 `tests/` 下的 `.py` 拉进
#          lint 的 `.py` 面（该面**只在 `tools/` 子树**）⇒ **立刻引爆存量违规**；
#          ② 会让 `tools/gates/uncovered-files.txt` 类别⑪ 的登记**过期**
#          （该文件一旦被覆盖 ⇒ 差集判据判红「登记条目已过期」）；③ 会动 `tools/`
#          直属 `.py` 的扇出（plancheck L016 硬阈）⇒ ⇒ **三处联动** ⇒
#          改注册面（一处）比搬家（三处）更省事、副作用更小。
#        ⇒ 解析顺序**先 `tools/` 后仓库根** ⇒ 既有 29 个门禁块的路径语义**逐字不变**。
#      ★ **无条件注册**（同 `ledger_refs`）：基线缺失时门禁**仍注册**，以 rc=3 显式
#        SKIPPED 暴露，而不是静默消失；另有 `tools/gates/gatereg.py` 判据⑤核对基线
#        文件**存在** ⇒ 同一缺失在注册表自检那里是**硬红** ⇒ 两层互补。
#      ★ **自测项**：与 `contract_check` / `structfloat` / `ledger_refs` 同理 ⇒
#        只注册主判据的话，判据一旦退化成「什么都不报」，主判据恒绿 ⇒ 门禁**假绿**
#        ⇒ 二者缺一不可。
#
set(XN_TOOLS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/tools")

# ── 门禁辅助函数 ────────────────────────────────────────────────────────────
function(xn_add_gate)
    cmake_parse_arguments(A "" "NAME;SCRIPT;TEST" "ARGS" ${ARGN})

    if(NOT A_SCRIPT OR NOT A_NAME)
        message(FATAL_ERROR "xn_add_gate 缺少 NAME 或 SCRIPT")
    endif()
    # ★ SCRIPT 解析顺序（rev6）：**先 `tools/` 下**（历史惯例：绝大多数门禁脚本
    #   都在那里）**再仓库根下**（测试层脚本，如 `tests/Contract/scan_enums.py`）。
    #   ⇒ 门禁脚本**可以住在自己的主题旁边**，不必先搬家到 `tools/`。
    #   ⇒ 既有门禁块的路径语义**逐字不变**（它们的脚本都在 `tools/` 下 ⇒ 命中第一顺位）。
    set(_script_path "${XN_TOOLS_DIR}/${A_SCRIPT}")
    if(NOT EXISTS "${_script_path}"
       AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${A_SCRIPT}")
        set(_script_path "${CMAKE_CURRENT_SOURCE_DIR}/${A_SCRIPT}")
    endif()
    if(NOT EXISTS "${_script_path}")
        # 工具尚未落地时如实登记为"待实现"，而不是注册一个必然失败的 ctest 项
        # ——后者会让 `ctest` 永远红，反而掩盖真实回归。
        message(STATUS "XN 门禁 ${A_NAME}：工具 ${A_SCRIPT} 尚未落地，暂不注册 ctest 项")
        set_property(GLOBAL APPEND PROPERTY XN_PENDING_GATES "${A_NAME}(${A_SCRIPT})")
        return()
    endif()

    set(_test_name ${A_TEST})
    if(NOT _test_name)
        set(_test_name "xn_gate_${A_NAME}")
    endif()

    add_test(NAME ${_test_name}
             COMMAND ${Python3_EXECUTABLE} "${_script_path}" ${A_ARGS}
             WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")

    set_tests_properties(${_test_name} PROPERTIES
        LABELS "gate"
        TIMEOUT 600)
    message(STATUS "XN 门禁已注册: ${A_NAME} -> ${A_SCRIPT}")
endfunction()

# ── G1 构建 ─────────────────────────────────────────────────────────────────
# 由 xn_flags 的 -Werror/-WX 在编译期强制，无需独立 ctest 项。
# 但"五预设都能配"需要单独验证——它捕获的是 configure 期失败（比编译早得多）。

# ── G4 结构：依赖只向下 ─────────────────────────────────────────────────────
xn_add_gate(
    NAME    depscan
    SCRIPT  depscan.py
    TEST    xn_gate_depscan
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

# ── G4 结构：盒式头 / 扇出 / include 守卫 ───────────────────────────────────
xn_add_gate(
    NAME    plancheck
    SCRIPT  plancheck.py
    TEST    xn_gate_plancheck
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

# ── G3 静态检查 ─────────────────────────────────────────────────────────────
xn_add_gate(
    NAME    lint
    SCRIPT  lint.py
    TEST    xn_gate_lint
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

# ── G5 ABI 快照冻结 ─────────────────────────────────────────────────────────
if(NOT EXISTS "${XN_ABI_BASELINE}")
    message(STATUS "XN G5：基线 ${XN_ABI_BASELINE} 尚未生成（首次冻结阶段）")
else()
    xn_add_gate(
        NAME    abi
        SCRIPT  abi.py
        TEST    xn_gate_abi
        ARGS    --check --baseline "${XN_ABI_BASELINE}"
                --root "${CMAKE_CURRENT_SOURCE_DIR}/include/XN")
endif()

# ── G6 性能门禁 ─────────────────────────────────────────────────────────────
# 只在 release 构型下有效：dev 构型的耗时数字无意义，比对它是噪声。
# ⚠️ **订正（2026-10-23，负责人 D-246 独立复验时实测发现）**：原条件只判
#   「release 构型」＋「基线文件存在」，**没有判 `xn_bench` 目标是否存在** ⇒
#   ⇒ **Release ＋ `XN_BUILD_BENCH=OFF` 的构型在 CMake generate 阶段就失败**：
#   `Error evaluating generator expression: $<TARGET_FILE:xn_bench>`（实测）。
#   ⇒ ⇒ 也就是说台账里「Release 构型可编译」这条断言**只在 bench 开着时成立**。
#   ⇒ 修法：**同时**判 `TARGET xn_bench` ⇒ 目标不存在 ⇒ 如实登记为跳过（不是失败）。
if(XN_BUILD_TYPE_LOWER STREQUAL "release" AND EXISTS "${XN_BENCH_BASELINE}" AND TARGET xn_bench)
    xn_add_gate(
        NAME    benchgate
        SCRIPT  benchgate.py
        TEST    xn_gate_bench
        ARGS    --baseline "${XN_BENCH_BASELINE}"
                --bench "$<TARGET_FILE:xn_bench>")
else()
    message(STATUS "XN G6：跳过性能门禁比对（跳过是设计行为，非失败）。"
                   "本门禁生效须三者**同时**成立：① 构型为 release ② 基线文件存在 "
                   "③ bench 目标 xn_bench 已构建。"
                   "★ 最常见的根因是 ③ 不成立——**bench 目标未构建**"
                   "（XN_BUILD_BENCH=OFF，或该构型不含 bench 目标）⇒ 无从取到耗时可比对；"
                   "**此因与构型名无关，即使构型为 release 也一样**。"
                   "本次未同时满足上述三条（当前构型 '${CMAKE_BUILD_TYPE}'）⇒ 跳过。")
endif()

# ── 幽灵 API / 死选项 ───────────────────────────────────────────────────────
xn_add_gate(
    NAME    ghostapi
    SCRIPT  ghostapi.py
    TEST    xn_gate_ghostapi
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    deadopts
    SCRIPT  deadopts.py
    TEST    xn_gate_deadopts
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

# ── G8 NC 语义门禁（本引擎特有）────────────────────────────────────────────
# 为什么必须有：模态压缩、块合并、圆弧拟合都是"改写程序"的变换，
# 每一处都可能产生**语法合法但语义错误**的 NC。传统 C++ 门禁查不出这种问题，
# 因为它们看的是源码而不是产物。必须对产物做二次解析验证。
#
# ★ W272：**把「产物从哪来」接上**（堵「0 产物 ⇒ 静默绿」那条洞）。
#   此前本门禁只扫**源码树**里的 `artifacts/nc/*.nc` ⇒ 而 `artifacts/` 被
#   `.gitignore:50` 排除、**不入库** ⇒ ⇒ **新克隆上树内根本没有产物** ⇒
#   `tools/ncsyntax.py` 此前在「0 产物」时**静默返回 0**（空转绿）。
#   ⇒ 现在把 demo 二进制传给门禁：`tools/ncsyntax.py --demo <xn_demo>` ⇒
#     工具在**仓库外**的临时目录里跑一遍 demo ⇒ demo 的 `FindRepoRoot()` 找不到
#     仓库根 ⇒ 产物落在 `<临时目录>/artifacts/nc/` ⇒ **本门禁自己拿到产物**
#     ⇒ ⇒ **不依赖仓内残留**（也不污染源码树）。
#   ⚠️ **没有 demo 目标时**：退回**树扫描** ⇒ 树内若也没有产物 ⇒ 工具
#     **显式非零**（rc=3，消息明写「产物生成步骤未接入/失败 ⇒ 本门禁本次未生效」）
#     ⇒ 纪律③（**本文件 8-9 行**：「因为环境不具备而跳过必须**显式 SKIPPED(非零)**，
#     绝不静默通过」）—— **绝不**出现「0 产物 ⇒ 绿」。
set(_xn_g8_demo_arg)
if(TARGET xn_demo)
    list(APPEND _xn_g8_demo_arg --demo "$<TARGET_FILE:xn_demo>")
else()
    message(STATUS "XN G8：demo 目标不存在 ⇒ 本门禁**没有产物来源** ⇒ "
                   "若树内也无 NC 产物，本门禁将**显式非零**（纪律③，不静默通过）")
endif()
xn_add_gate(
    NAME    ncsyntax
    SCRIPT  ncsyntax.py
    TEST    xn_gate_ncsyntax
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}" ${_xn_g8_demo_arg})

# ── GC 契约交叉校验（公共头 ↔ 文档的符号一致性）────────────────────────────
# 为什么必须有：它查的是**跨文件**的一致性——"文档/头里引用的符号在公共头里不存在"
# （C2 悬挂引用）与"头里的 include 守卫/包含白名单不自洽"（C1/C3）。这类缺陷
# **任何单文件静态检查都查不出**（每个文件单独看都合法），只有把头与文档放在一起
# 对照才暴露 ⇒ ⇒ 必须是一道**独立**门禁，不能指望 lint/depscan 顺带覆盖。
# 2026-10-21（W136 / D-169 ④）：此前本工具**未注册** ⇒ 判据缺陷长期不可见（W132 已修判据）。
#
# 为什么拆成**两项**：
#  ① `xn_gate_contract_check` —— 主判据（扫 include/XN/** 与 txt/XN/**）。
#  ② `xn_gate_contract_check_selftest` —— **鉴别力护栏**（工具自带的 18 组正反例）。
#     只注册 ① 的话，判据一旦退化成"什么都不报" ⇒ 主判据恒绿 ⇒ 门禁**假绿**；
#     ② 保证"判据本身还能判红"（它跑的是合成用例，不依赖仓库内容 ⇒ 不会被历史债染红）。
xn_add_gate(
    NAME    contract_check
    SCRIPT  contract_check.py
    TEST    xn_gate_contract_check
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    contract_check_selftest
    SCRIPT  contract_check.py
    TEST    xn_gate_contract_check_selftest
    ARGS    --selftest --root "${CMAKE_CURRENT_SOURCE_DIR}")

# ── GD 结构体承载浮点的入参审计（D-94 / W225）────────────────────────────────
# 浮点入参**藏在结构体指针里**时，按入口签名枚举 "double token" 的那类审计
# （W45 的 31 条名单）**根本覆盖不到** ⇒ 这一类必须有独立门禁（D-94 ③）。
# 判据＝「台账式」：枚举出的 (入口, 结构体, 浮点字段) 三元组清单 vs 审计台账
# `tools/structfloat-audit.txt` ⇒ **清单有、台账无 ⇒ 未审计 ⇒ 判红**；
# **台账有、清单无 ⇒ 陈旧条目 ⇒ 判红**（台账只减不增，防假绿）。
# ★ 接线的前置条件（D-94 ③ 原文「清零到 0 时才接进本文件」）在 2026-10-22 首次满足。
# ★ 为什么也注册**自测项**：与 `contract_check` 同理 —— 只注册主判据的话，判据一旦退化成
#   "什么都不报"，主判据恒绿 ⇒ 门禁**假绿** ⇒ 两项缺一不可。
# ★ 不设"台账文件存在才注册"的条件（门禁"不见了"比"门禁红了"更危险，D-161 ②）⇒ 直接注册。
xn_add_gate(
    NAME    structfloat
    SCRIPT  structfloat.py
    TEST    xn_gate_structfloat
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    structfloat_selftest
    SCRIPT  structfloat.py
    TEST    xn_gate_structfloat_selftest
    ARGS    --selftest --root "${CMAKE_CURRENT_SOURCE_DIR}")

# ── 十工具自测全部接线（W240 / P2）────────────────────────────────────────────
# ★ 为什么必须：10 个工具里只有 contract_check / structfloat 的自测进了 ctest
#   ⇒ 另 8 台工具的**判据退化完全不可见**。而「判据退化 ⇒ 主判据恒绿 ⇒ 门禁假绿」
#   正是 D-169 ④ 当初修 contract_check 的**全部动机** ⇒ 同样的洞在另外 8 个工具上
#   原样开着 ⇒ ⇒ 本波全部接线。
# ★ 每一项的判据 = 该工具自带的正反例组：任一组不满足 ⇒ 非零退出 ⇒ 红。
# ★ 八项全部：只读仓库、不依赖网络、不写主树（实测：10 台自测跑完 git status 无变化）。
xn_add_gate(
    NAME    depscan_selftest
    SCRIPT  depscan.py
    TEST    xn_gate_depscan_selftest
    ARGS    --selftest --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    plancheck_selftest
    SCRIPT  plancheck.py
    TEST    xn_gate_plancheck_selftest
    ARGS    --selftest --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    lint_selftest
    SCRIPT  lint.py
    TEST    xn_gate_lint_selftest
    ARGS    --selftest --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    ghostapi_selftest
    SCRIPT  ghostapi.py
    TEST    xn_gate_ghostapi_selftest
    ARGS    --selftest --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    deadopts_selftest
    SCRIPT  deadopts.py
    TEST    xn_gate_deadopts_selftest
    ARGS    --selftest --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    ncsyntax_selftest
    SCRIPT  ncsyntax.py
    TEST    xn_gate_ncsyntax_selftest
    ARGS    --selftest --root "${CMAKE_CURRENT_SOURCE_DIR}")

xn_add_gate(
    NAME    abi_selftest
    SCRIPT  abi.py
    TEST    xn_gate_abi_selftest
    ARGS    --selftest --root "${CMAKE_CURRENT_SOURCE_DIR}/include/XN")

# ⚠️ benchgate **没有 --root 参数**（tools/benchgate.py 的 argparse 里不存在）⇒
#   带上它 ⇒ argparse 报错 **rc=2** ⇒ 该项**恒红** ⇒ 实测反证见波次报告。
#   ⇒ 本项**只传 --selftest**（其自测是「自造数据驱动，非真实 xn_bench」⇒ 不依赖构建产物）。
xn_add_gate(
    NAME    benchgate_selftest
    SCRIPT  benchgate.py
    TEST    xn_gate_benchgate_selftest
    ARGS    --selftest)

# ── GE 门禁注册表自检（W240 / P1）─────────────────────────────────────────────
# ★ 堵台账 6520「**门禁『不见了』比『门禁红了』更危险**」＋ 6521「必须显式核对测试
#   清单（`ctest -N`），不能只看『全绿』」—— 这条纪律此前**纯人工**。
#   判据：与冻结清单 `tools/gates/gatereg-expect.txt` **双向逐项比对**（按 TEST 名）：
#   期望有而实际无 ⇒「门禁不见了」⇒ 红；实际有而期望无 ⇒「未登记的门禁」⇒ 红；
#   同名但 SCRIPT 不同 ⇒ 红；块数 ≠ 登记数 ⇒ 红；任一 SCRIPT 文件缺失 ⇒ 红；
#   任一基线文件缺失 ⇒ 红。
# ★ **本块自身也登记在清单里** ⇒ 清单与文件自洽（自登记不是特例）。
# ★ 不设"清单文件存在才注册"的条件（工具被挪走时门禁会静默消失 ⇒ 那正是本门禁要堵的洞）。
xn_add_gate(
    NAME    gatereg
    SCRIPT  gates/gatereg.py
    TEST    xn_gate_gatereg
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

# ── GF 输出产物逐字节基线（W240 / P3；W256 增加 XK=ON 构型档）────────────────
# ★ 为什么必须有：台账里「demo stdout 逐字节不变」这类断言出现 **118** 次，且被
#   D-221 ② 当作**行为保持型优化的唯一硬证据**；但此前 `git grep` 只在台账自身命中
#   ⇒ 代码／测试／工具**零命中** ⇒ 这条「证据」**没有任何机器检查**。
# ★ 归一化 5 条（N1 CRLF→LF／N2 仓库根→`<ROOT>`／N3 构建目录→`<BUILD>`／
#   N4 ISO 时间戳→`<TS>`／N5 日期→`<DATE>`）⇒ 机器相关串不进哈希。
# ★ **非确定性 ⇒ 判红**（同一产物两遍哈希不同 ⇒ 判红，不静默跳过）。
# ★ **纪律**：demo 输出**故意变更**时，必须**在同一个提交里**重拍基线 ⇒ 变更因此
#   变成**显式的**；**不得**先改行为、事后补基线。
# ★★ **构型分档（W256）**：`XN_WITH_XK=ON` 构型里 demo **真的**跑起毛坯实体／
#   残料模型／材料核算／过切校核 ⇒ stdout **合法地**多出内容 ⇒ 与 XK=OFF 构型
#   **不可共用**一份基线（共用 ⇒ 拿 XK=ON 的产物去比 XK=OFF 的基线 ⇒ 假红）。
#   ⇒ 基线**分档**：`output-baseline.txt`（XK=OFF，**逐字节不动**）／
#     `output-baseline-xk-on.txt`（XK=ON）。
#   ⇒ **构型由构建系统显式传入**（`--config`）：门禁**不许猜**（猜 = 拿错基线比）。
#   ⇒ 工具内部另有**构型自检**（用 demo stdout 的 XK=OFF 真标记核对二进制的
#     **实际**构型）⇒ 声明与实测不符 ⇒ **判红** ⇒ 挡住「拿错基线比」的假红/假绿。
if(TARGET xn_demo)
    if(XN_WITH_XK)
        set(_xn_ob_config "xk-on")
    else()
        set(_xn_ob_config "xk-off")
    endif()
    xn_add_gate(
        NAME    output_baseline
        SCRIPT  gates/output_baseline.py
        TEST    xn_gate_output_baseline
        ARGS    --demo "$<TARGET_FILE:xn_demo>" --root "${CMAKE_CURRENT_SOURCE_DIR}"
                --config ${_xn_ob_config})
else()
    message(STATUS "XN GF：demo 目标不存在，跳过输出基线门禁（跳过是设计行为，非失败）")
endif()

# ── GF 自测（鉴别力护栏）────────────────────────────────────────────────────
# ★ 与 `contract_check` / `structfloat` 同理：只注册主判据的话，判据一旦退化成
#   「什么都不报」，主判据恒绿 ⇒ 门禁**假绿** ⇒ 两项缺一不可。
# ★ 本项**不需要** demo 二进制（自测用合成正反例，在临时目录里跑）⇒
#   **不放在** `if(TARGET xn_demo)` 里。
xn_add_gate(
    NAME    output_baseline_selftest
    SCRIPT  gates/output_baseline.py
    TEST    xn_gate_output_baseline_selftest
    ARGS    --selftest)

# ── GH 本次构型的 ctest 项核对（W272：堵「条件注册的门禁静默消失」）──────────
# ★ 为什么必须有：`abi` / `benchgate` / `output_baseline` 是**条件注册**的 ⇒
#   它们**不注册**时，**ctest 项数变少，但 ctest 仍然全绿** ⇒ 「门禁不见了」
#   **无人发现**。而 `gatereg.py` 只核「`xn_add_gate(` **注册块**存在」
#   （**源码级**）⇒ **不核**「本次构型下真的产出了对应的 ctest 项」（**构型级**）
#   ⇒ ⇒ 两层合起来才不留那条洞。
# ★ **ctest 项列表从哪来**：读构建目录下的 `CTestTestfile.cmake`（**configure
#   之后就有** ⇒ **不依赖构建成功**；`ctest -N` 需要构建成功 ⇒ 不用它）。
# ★ **构建目录参数化传入**（`${CMAKE_BINARY_DIR}`）⇒ **不许硬编码路径**
#   （本仓构建目录常在 `/tmp/xxx` 或 `build/`）。
# ★ **两种情形都判**：条件**应当**满足但块没出现 ⇒ 红（门禁被无声删掉）；
#   条件**不**满足且块没出现 ⇒ 绿（**设计行为**，如 Dev 构型不注册 benchgate）。
#   条件块**未登记**注册条件 ⇒ 红（登记在 `tools/gates/gateitems-expect.txt`）。
xn_add_gate(
    NAME    gateitems
    SCRIPT  gates/gateitems.py
    TEST    xn_gate_gateitems
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}" --build-dir "${CMAKE_BINARY_DIR}")

# ── GH 自测（鉴别力护栏）────────────────────────────────────────────────────
# ★ 与 `contract_check` / `structfloat` 同理：只注册主判据的话，判据一旦退化成
#   「什么都不报」，主判据恒绿 ⇒ 门禁**假绿** ⇒ 两项缺一不可。
# ★ 本项**不需要**构建目录（自测用合成夹具，在临时目录里跑）。
xn_add_gate(
    NAME    gateitems_selftest
    SCRIPT  gates/gateitems.py
    TEST    xn_gate_gateitems_selftest
    ARGS    --selftest)

# ── GI 静态门禁覆盖面核对（W272：堵「被编译、但零静态检查的代码区」）────────
# ★ 为什么必须有：有一整块代码区**被编译、但零静态检查** ⇒ 没人知道 ⇒ 没人管。
#   本波**只做「登记式」**：把「未受检文件」**显式登记**下来 ⇒
#   差集 = tracked − 已覆盖 − 已登记 ⇒ **非空 ⇒ 红**
#   ⇒ ⇒ **新增一个文件却没人管 ⇒ 立刻响**。
# ★ **覆盖面从门禁脚本里读出来**（`tools/gates/scan-surface.txt` 的**锚点**
#   机制：每条规则都带该门禁脚本里**逐字**存在的代码片段 ⇒ 每次运行都回读核对
#   ⇒ 锚点对不上 ⇒ 判红 ⇒ **覆盖面不会悄悄失真**）。
# ★ **刻意不**把 `bench/` ＋ `demo/` 拉进 lint/plancheck/depscan 的扫描面
#   （那会立刻引爆一批存量违规 ⇒ 需要另一轮专门消化）。
xn_add_gate(
    NAME    coverage
    SCRIPT  gates/coverage.py
    TEST    xn_gate_coverage
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

# ── GI 自测（鉴别力护栏）────────────────────────────────────────────────────
xn_add_gate(
    NAME    coverage_selftest
    SCRIPT  gates/coverage.py
    TEST    xn_gate_coverage_selftest
    ARGS    --selftest)

# ── GJ 台账引用体检门禁（存量基线 ＋ strict；W285）────────────────────────────
# ★ 语义见文件头 rev5：**只对新增失效引用判红**；基线内的存量失效只打印
#   （让人知道还欠多少）⇒ 门禁**不会**因为存量未清而恒红。
# ★ **无条件注册**（**刻意**不设「基线存在才注册」的条件）⇒
#   ① 本块**不**进 `tools/gates/gateitems-expect.txt` 的条件登记
#      （那是对**条件注册**块的要求；`gateitems` 的判据①会核对本块在本次构型
#      的 ctest 列表里**确实出现**）；
#   ② 基线缺失时门禁**仍注册** ⇒ 以 rc=3 显式 SKIPPED 暴露，而不是静默消失
#      （台账 6520：门禁「不见了」比「门禁红了」更危险）。
xn_add_gate(
    NAME    ledger_refs
    SCRIPT  ledger_refs.py
    TEST    xn_gate_ledger_refs
    ARGS    --gate --root "${CMAKE_CURRENT_SOURCE_DIR}"
            --gate-baseline "${CMAKE_CURRENT_SOURCE_DIR}/docs/LEDGER/ledger-refs-baseline.txt")

# ── GJ 自测（鉴别力护栏）────────────────────────────────────────────────────
# ★ 与 `contract_check` / `structfloat` 同理：只注册主判据的话，判据一旦退化成
#   「什么都不报」，主判据恒绿 ⇒ 门禁**假绿** ⇒ 二者缺一不可。
# ★ 本项**不需要**仓库内容（自测用合成正反例，在临时目录里跑）⇒
#   **不放在**任何条件里。
xn_add_gate(
    NAME    ledger_refs_selftest
    SCRIPT  ledger_refs.py
    TEST    xn_gate_ledger_refs_selftest
    ARGS    --gate-selftest)

# ★ **两档退出码的第二档（环境 / 前置未就绪）**：rc=3 ⇒ ctest 显示 SKIPPED（非零）
#   ⇒ **绝不静默假绿**（纪律③：`cmake/XNGates.cmake:8-9`）。
# ★ 用 `if(TEST ...)` 包裹：工具脚本缺失时 `xn_add_gate` 会**不创建**该 ctest 项
#   ⇒ 无条件 `set_tests_properties` 会让 configure 直接报错（把「工具缺失」变成
#   configure 失败 ⇒ 反而掩盖真实原因）⇒ 这里必须先问 TEST 存不存在。
if(TEST xn_gate_ledger_refs)
    set_tests_properties(xn_gate_ledger_refs PROPERTIES SKIP_RETURN_CODE 3)
endif()

# ── GK 契约枚举/结构体覆盖门禁（存量基线 ＋ strict；W300）────────────────────
# ★ 语义见 `tests/Contract/scan_enums.py` 文件头：**只对新增漏登记判红**；
#   基线内的存量漏登记只打印 ⇒ 门禁**不会**因为存量未清而恒红。
#   采集面＝公共头 `include/XN` 里**已声明、而契约测试未登记**的枚举与带布局结构体
#   ⇒ 「枚举即 ABI，漏一个即未冻结」这条纪律从此**有牙齿**。
# ★ **两档退出码**：rc=1 ＝ 产品缺陷（新增漏登记 / 基线过期 / 基线格式问题 /
#   **不可入基线的契约破损**：值不符 / 快照多出 / ODR / 解析缺口）；
#   rc=3 ＝ 环境或前置未就绪（**基线缺失**）⇒ 本块配 `SKIP_RETURN_CODE 3`
#   ⇒ ctest 侧显示为 **SKIPPED（非零）** ⇒ **绝不静默假绿**（纪律③）。
# ★ **无条件注册**（同 `ledger_refs`）：门禁「不见了」比「门禁红了」更危险
#   （台账 6520 / D-161 ②）⇒ 基线缺失时门禁**仍注册**，以 rc=3 显式暴露。
# ★ **SCRIPT 住在 `tests/Contract/`**（rev6 的 SCRIPT 解析放宽）⇒ 本工具的**主题**
#   就是契约测试层 ⇒ 住在主题旁边，不必搬进 `tools/`（理由见 rev6 记录）。
xn_add_gate(
    NAME    scan_enums
    SCRIPT  tests/Contract/scan_enums.py
    TEST    xn_gate_scan_enums
    ARGS    --gate --root "${CMAKE_CURRENT_SOURCE_DIR}"
            --gate-baseline "${CMAKE_CURRENT_SOURCE_DIR}/tests/Contract/enum-coverage-baseline.txt")

# ★ **自测项**：与 `contract_check` / `structfloat` / `ledger_refs` 同理 ⇒
#   只注册主判据的话，判据一旦退化成「什么都不报」，主判据恒绿 ⇒ 门禁**假绿**
#   ⇒ 二者缺一不可。
xn_add_gate(
    NAME    scan_enums_selftest
    SCRIPT  tests/Contract/scan_enums.py
    TEST    xn_gate_scan_enums_selftest
    ARGS    --selftest)

if(TEST xn_gate_scan_enums)
    set_tests_properties(xn_gate_scan_enums PROPERTIES SKIP_RETURN_CODE 3)
endif()

# ── G04 bench 实测状态直方图门禁（D-274 · 编排条目 G-04）────────────────────
# ★ **为什么必须有**：bench 的 `Suite` 结构**没有 status 字段** ⇒ `xn_bench --list`
#   只反映「是否登记」（26 行全 `OK`）⇒ 而**真实跑**是 10 个 `XK_PENDING` ＋
#   1 个 `PARTIAL`（其余 15 个 `OK`）⇒ ⇒ **状态是跑出来的，不是登记出来的**
#   ⇒ ⇒ 「一个套件悄悄从 `OK` 掉到 `PARTIAL`」在 Dev 构型下**无人发现**
#   ⇒ ⇒ 本门禁把「实测状态」这条**此前零机器检查**的事实变成常驻判据
#   （冻结清单 `tools/gates/benchstatus-expect.txt` ＋ 双向差集 ＋ 恒等式）。
#
# ★ **注册方式**：与 G6 的 `benchgate` 一样**需要 `xn_bench` 的实际输出**，
#   但**刻意**采用**无条件注册**（`if(TARGET xn_bench)` 只决定**是否传
#   `--bench`**）——理由：条件注册的门禁**不注册时 ctest 项数变少、但仍然全绿**
#   （D-161 ②「门禁『不见了』比『门禁红了』更危险」）⇒ ⇒ 宁可让本项在缺 bench
#   时**显式 SKIPPED**（工具返 rc=3 ＋ `SKIP_RETURN_CODE 3`），也不要让它
#   **静默消失**。★ 因本块**不是条件注册块** ⇒ **不进**
#   `tools/gates/gateitems-expect.txt` 的条件登记（那一本只登记条件块）。
#
# ★ **退出码刻意不同于其它门禁**：本门禁的**绿态退出码是 1**（不是 0）——
#   判据是「bench 进程在严格模式下的退出码**恰为 1**（有套件未测成功 ⇒ 进程
#   返 1）**且**实测状态直方图 == 冻结清单的直方图」⇒ ⇒ ctest 侧**不能**用
#   `WILL_FAIL`（实测：它会把 rc=2 的**判红一并放行** ⇒ 假绿）⇒ ⇒ 只用
#   `PASS_REGULAR_EXPRESSION`（实测：对「退出码非 0 **且**输出命中正则」的测试
#   判 PASSED）＋ `SKIP_RETURN_CODE 3`（环境未就绪 ⇒ 显式 SKIPPED）。
# ★ **构型分档（W-5 / D-295 ⑤ 基建债销案）**：bench 的**实测状态**随**构型**而异
#   （XK=OFF 时 `P-04`（毛坯-零件布尔）测不到 ⇒ `XK_PENDING`；XK=ON 时它**真能跑**
#   ⇒ `OK`）⇒ ⇒ 拿 `xk-off` 档的清单去比 XK=ON 的读数 ⇒ **假红**
#   （D-295 ② 实测：状态不符 2 条）⇒ ⇒ 故**按构型分档**。
#   ★ **构型由构建系统显式传入**（取 `XN_WITH_XK` 的实际取值）⇒ **门禁不许猜**
#     （猜 = 拿错基线比 = 假红 / 假绿，**二者都更坏**）；**不给 `--config`** ⇒
#     工具沿用 `xk-off` 档 ⇒ **既有行为逐字不变**。
#   ★ **清单路径不在此处拼**：由 `tools/gates/benchstatus.py` 的 `EXPECT_RELS`
#     **单一真源**按 `--config` 解析 ⇒ ⇒ 路径**只写一处** ⇒ 不会两处漂移
#     （★ 反面：此处若写死 `--expect`，则「工具改了默认档」与「构建系统写死的路径」
#     两处会**悄悄对不上** ⇒ 拿错基线比）。
if(XN_WITH_XK)
    set(_xn_bs_config "xk-on")
else()
    set(_xn_bs_config "xk-off")
endif()
set(_xn_bs_args --root "${CMAKE_CURRENT_SOURCE_DIR}"
                 --config ${_xn_bs_config}
                 --build-type "${CMAKE_BUILD_TYPE}")
if(TARGET xn_bench)
    list(APPEND _xn_bs_args --bench "$<TARGET_FILE:xn_bench>")
else()
    message(STATUS "XN G04：bench 目标 xn_bench 不存在 ⇒ 本门禁**无实测数据来源**"
                   "⇒ 运行时以 rc=3 显式 SKIPPED（不是失败，也不是静默绿）")
endif()
xn_add_gate(
    NAME    bench_status
    SCRIPT  gates/benchstatus.py
    TEST    xn_gate_bench_status
    ARGS    ${_xn_bs_args})

# ── G04 自测（鉴别力护栏）────────────────────────────────────────────────────
# ★ 与 `contract_check` / `structfloat` / `ledger_refs` 同理：只注册主判据的话，
#   判据一旦退化成「什么都不报」，主判据恒绿 ⇒ 门禁**假绿** ⇒ 两项缺一不可。
# ★ 本项**不需要** bench 二进制（自测用合成正反例，在临时目录里跑）⇒
#   **不放在**任何条件里。
xn_add_gate(
    NAME    bench_status_selftest
    SCRIPT  gates/benchstatus.py
    TEST    xn_gate_bench_status_selftest
    ARGS    --selftest)

# ★ **ctest 侧的包装**（承接本门禁**刻意**的非 0 绿态退出码）：
#   ① `PASS_REGULAR_EXPRESSION "GATE-VERDICT: GREEN rc=1"` ⇒ 判词行命中即 PASS
#      （实测：ctest 4.2.3 对「退出码 1 ＋ 输出命中正则」的测试判 PASSED）；
#   ② `SKIP_RETURN_CODE 3` ⇒ 工具的 rc=3（环境/前置未就绪，如**非 release
#      构型**）⇒ ctest 显示 **SKIPPED（非零）** ⇒ **绝不静默假绿**
#      （纪律③：本文件 8-9 行）。
# ⚠️ **不得**加 `WILL_FAIL`（实测：它会把 rc=2 的判红一并放行 ⇒ 假绿）。
if(TEST xn_gate_bench_status)
    set_tests_properties(xn_gate_bench_status PROPERTIES
        PASS_REGULAR_EXPRESSION "GATE-VERDICT: GREEN rc=1"
        SKIP_RETURN_CODE 3)
endif()

# ── GL 桩点三档口径门禁（D-274 G-01）────────────────────────────────────────
# ★ **为什么必须有**：仓里的「桩点」此前是**人工按字面**数出来的（约 49/50 处），
#   而那些桩点里混着三种**性质完全不同**的返回：
#     ① 整函数未实现（整个入口就是桩）⇒ 工作量＝新写一份原语；
#     ② 分支拒绝（入口是真实实现，只对某个参数组合显式拒绝）⇒ 工作量＝补一个分支；
#     ③ 纯 XK 降级（本仓实现已存在，只因几何内核缺席而诚实返回未实现）
#        ⇒ 工作量＝等 XK，**不是**新写原语。
#   ⇒ 三者混列 ⇒ 排期估工**严重失真**（把 21 个真缺口当成 21 份新写工作量）
#   ⇒ ⇒ 「这是接线还是新原语」必须由**机器**判，不能由人判。
# ★ **判据（双向，逐项）**：与冻结清单 `tools/gates/stubclass-expect.txt`
#   **双向逐项比对** —— 期望有而实际无 ⇒ 红；实际有而期望无 ⇒ 红；
#   档位不符 ⇒ 红；三档计数（COUNT 行）与桩点总数（STUBS 行）不符 ⇒ 红。
#   ⇒ 「29 个对外入口的定性」从此**每次提交都被复算**。
# ★ **本工具有 `--root` 参数**（★ 与 `benchgate` 相反：那个**没有** `--root`，
#   带上它 ⇒ argparse 报错 rc=2 ⇒ 该项恒红 ⇒ 见本文件第 387-389 行的记录）。
# ★ **自测项**：与 `contract_check` / `structfloat` 同理 —— 只注册主判据的话，
#   判据一旦退化成「什么都不报」⇒ 主判据恒绿 ⇒ 门禁**假绿** ⇒ 两项缺一不可。
#   自测含**阳性对照**（造一个确属「分支拒绝」的样本 ⇒ 钉住它归第 2 档而非第 1 档）
#   ＋ **状态转译回声单列**（`case …NOT_IMPLEMENTED:` 不是桩点）
#   ＋ **错误传播排除**（`return st;` 不是桩点）。
xn_add_gate(
    NAME    stubclass
    SCRIPT  gates/stubclass.py
    TEST    xn_gate_stubclass
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

# ★ **两档退出码的第二档（环境 / 前置未就绪）**：rc=3 ⇒ ctest 显示 SKIPPED（非零）
#   ⇒ **绝不静默假绿**（纪律③：`cmake/XNGates.cmake:8-9`）。
#   触发条件：冻结清单 `tools/gates/stubclass-expect.txt` 缺失（⇒ 无从比对）。
#   另有**一道硬门禁**：`tools/gates/gatereg.py` 判据⑤核对冻结清单**存在**
#   ⇒ 同一缺失在注册表自检那里是**硬红** ⇒ 两层互补，不会只靠 SKIP 放行。
if(TEST xn_gate_stubclass)
    set_tests_properties(xn_gate_stubclass PROPERTIES SKIP_RETURN_CODE 3)
endif()

xn_add_gate(
    NAME    stubclass_selftest
    SCRIPT  gates/stubclass.py
    TEST    xn_gate_stubclass_selftest
    ARGS    --selftest)

# ── G-新：几何准备待裁判据的**变异体自证**（把「判据退化了会自己报出来」搬进机器）──
# ★ **要解决的问题**：四条几何准备待裁判据（自交 P4 / 环深 P5 / 胶囊 P6 / 零阈 P7）
#   的**鉴别力**此前只有**负责人侧的人工探针**钉住 ⇒ ⇒ 常驻测试里只有**正向断言**
#   ⇒ ⇒ 「判据哪天退化了」**不会有人知道** ⇒ ⇒ 本门禁把那份证据**搬进机器**：
#   把判据源码**在临时目录里变异**、重编译、用**真实常驻测试**跑 ⇒ ⇒ 断言
#   「变异后**必须判红**，且红在**指定用例**上」。
# ★ **依赖封闭性（本门禁成立的前提）**：`src/GeomPrep/Criteria.cpp` 只 include
#   **公共头** ＋ `<math.h>` ⇒ ⇒ 它**可单独编译**，且可连同**测试框架** ＋ **真实
#   常驻测试**一起**脱离主库**编译链接 ⇒ ⇒ 若将来该 TU 开始 include **私有头**或
#   **相对路径** ⇒ 本门禁**前置未就绪**（rc=3）⇒ ⇒ **不得**改成放宽判据。
# ★ **四档退出码**：0 = 绿（判据有鉴别力且门禁自身健康）／1 = 判红（判据失去鉴别力／
#   基线不健康／惰性对照转红／期望表脱节）／3 = 前置未就绪／4 = 对照无效（拒绝判定）。
#   ⇒ rc=3 用 `SKIP_RETURN_CODE 3` 承接 ⇒ **显式 SKIPPED，绝不静默假绿**。
# ★ **主树零写入**：判据源码被**复制**到临时目录后才变异 ⇒ 门禁自身零副作用。
# ★ **自测项**：只注册主判据的话，判据一旦退化成「什么都不报」⇒ 主判据恒绿 ⇒
#   门禁**假绿** ⇒ 二者缺一不可（与 `contract_check` / `structfloat` / `stubclass` 同理）。
xn_add_gate(
    NAME    critmut
    SCRIPT  gates/critmut.py
    TEST    xn_gate_critmut
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

if(TEST xn_gate_critmut)
    set_tests_properties(xn_gate_critmut PROPERTIES SKIP_RETURN_CODE 3)
endif()

xn_add_gate(
    NAME    critmut_selftest
    SCRIPT  gates/critmut.py
    TEST    xn_gate_critmut_selftest
    ARGS    --selftest)

# ── 汇总未落地门禁 ──────────────────────────────────────────────────────────
get_property(_pending GLOBAL PROPERTY XN_PENDING_GATES)
if(_pending)
    string(REPLACE ";" "\n  " _pending_str "${_pending}")
    message(STATUS "XN 门禁工具待落地（骨架期）:\n  ${_pending_str}")
endif()