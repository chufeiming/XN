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
if(XN_BUILD_TYPE_LOWER STREQUAL "release" AND EXISTS "${XN_BENCH_BASELINE}")
    xn_add_gate(
        NAME    benchgate
        SCRIPT  benchgate.py
        TEST    xn_gate_bench
        ARGS    --baseline "${XN_BENCH_BASELINE}"
                --bench "$<TARGET_FILE:xn_bench>")
else()
    message(STATUS "XN G6：仅 release 构型下有效，当前构型 '${CMAKE_BUILD_TYPE}' 跳过"
                   "（跳过是设计行为，非失败）")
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

# ── 汇总未落地门禁 ──────────────────────────────────────────────────────────
get_property(_pending GLOBAL PROPERTY XN_PENDING_GATES)
if(_pending)
    string(REPLACE ";" "\n  " _pending_str "${_pending}")
    message(STATUS "XN 门禁工具待落地（骨架期）:\n  ${_pending_str}")
endif()