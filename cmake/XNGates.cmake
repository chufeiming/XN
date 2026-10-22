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
set(XN_TOOLS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/tools")

# ── 门禁辅助函数 ────────────────────────────────────────────────────────────
function(xn_add_gate)
    cmake_parse_arguments(A "" "NAME;SCRIPT;TEST" "ARGS" ${ARGN})

    if(NOT A_SCRIPT OR NOT A_NAME)
        message(FATAL_ERROR "xn_add_gate 缺少 NAME 或 SCRIPT")
    endif()
    if(NOT EXISTS "${XN_TOOLS_DIR}/${A_SCRIPT}")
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
             COMMAND ${Python3_EXECUTABLE} "${XN_TOOLS_DIR}/${A_SCRIPT}" ${A_ARGS}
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
xn_add_gate(
    NAME    ncsyntax
    SCRIPT  ncsyntax.py
    TEST    xn_gate_ncsyntax
    ARGS    --root "${CMAKE_CURRENT_SOURCE_DIR}")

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

# ── GF 输出产物逐字节基线（W240 / P3）────────────────────────────────────────
# ★ 为什么必须有：台账里「demo stdout 逐字节不变」这类断言出现 **118** 次，且被
#   D-221 ② 当作**行为保持型优化的唯一硬证据**；但此前 `git grep` 只在台账自身命中
#   ⇒ 代码／测试／工具**零命中** ⇒ 这条「证据」**没有任何机器检查**。
# ★ 归一化 5 条（N1 CRLF→LF／N2 仓库根→`<ROOT>`／N3 构建目录→`<BUILD>`／
#   N4 ISO 时间戳→`<TS>`／N5 日期→`<DATE>`）⇒ 机器相关串不进哈希。
# ★ **非确定性 ⇒ 判红**（同一产物两遍哈希不同 ⇒ 判红，不静默跳过）。
# ★ **纪律**：demo 输出**故意变更**时，必须**在同一个提交里**重拍基线 ⇒ 变更因此
#   变成**显式的**；**不得**先改行为、事后补基线。
if(TARGET xn_demo)
    xn_add_gate(
        NAME    output_baseline
        SCRIPT  gates/output_baseline.py
        TEST    xn_gate_output_baseline
        ARGS    --demo "$<TARGET_FILE:xn_demo>" --root "${CMAKE_CURRENT_SOURCE_DIR}")
else()
    message(STATUS "XN GF：demo 目标不存在，跳过输出基线门禁（跳过是设计行为，非失败）")
endif()

# ── 汇总未落地门禁 ──────────────────────────────────────────────────────────
get_property(_pending GLOBAL PROPERTY XN_PENDING_GATES)
if(_pending)
    string(REPLACE ";" "\n  " _pending_str "${_pending}")
    message(STATUS "XN 门禁工具待落地（骨架期）:\n  ${_pending_str}")
endif()