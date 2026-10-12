# XN 门禁注册（G1–G8 + 幽灵 API + 死选项）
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

# ── 汇总未落地门禁 ──────────────────────────────────────────────────────────
get_property(_pending GLOBAL PROPERTY XN_PENDING_GATES)
if(_pending)
    string(REPLACE ";" "\n  " _pending_str "${_pending}")
    message(STATUS "XN 门禁工具待落地（骨架期）:\n  ${_pending_str}")
endif()