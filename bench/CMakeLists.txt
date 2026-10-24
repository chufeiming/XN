# ── XN 性能基准目标（G6 门禁）───────────────────────────────────────────────
#
# G6 只在 **release** 构型下有效（01 篇 §1.2 / 13 篇 §2）：开发构型带断言与插桩，
# 其耗时与分配行为和真实交付件不可比。根 `cmake/XNGates.cmake` 据此把 benchgate
# 门禁限定在 release —— 本文件与之对齐：**非 release 下目标照常构建**（供自检），
# 但打上警告、且 ctest 侧不注册测量项。

# ── 1. 空层库占位（骨架期）───────────────────────────────────────────────────
# 与 tests/CMakeLists.txt 共用同一份助手，避免两处各写一份而漂移。
# 路径按本文件所在目录的相对关系给出；助手文件缺失时如实报错（那会让空层库
# 在生成期失败，而不是让基准悄悄链接到残缺状态）。
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../tests/CMake/XnSkeletonLayers.cmake")
    include("${CMAKE_CURRENT_SOURCE_DIR}/../tests/CMake/XnSkeletonLayers.cmake")
    xn_attach_skeleton_layers()
else()
    message(STATUS "XN bench：未找到 tests/CMake/XnSkeletonLayers.cmake，"
                   "空层库占位未挂载（若配置期报 No SOURCES given to target，"
                   "请以 -DXN_BUILD_TESTS=ON 走 tests/ 路径或恢复该助手文件）")
endif()

# ── 2. xn_bench_harness 库（**harness 本体**；可被单测链接）────────────────
#
# ★ **为什么拆库**（台账 D-274 · 编排条目 G-03）：harness 此前**只能产出可执行
#   文件** ⇒ `xn_tests` **链接不到它** ⇒ ⇒ 「给 `xnb::BenchCtx::Note()` 写单测」
#   在拆库之前**根本不可能** ⇒ ⇒ 拆库是「把 UTF-8 尾字节吞缺陷（D-272 ⑤）
#   钉成**常驻**回归」的**前置条件**，两者是同一件事的两面。
#
# ★ **实现只编译一次**：`Bench.cpp` 归**本库**，`xn_bench` **链接**本库
#   （**不复制实现** ⇒ 不会出现"两份实现、两份行为"这种迟早分叉的副本）。
# ★ **`main()` 不进库**：`BenchMain.cpp`（26 个套件的实现 ＋ 程序入口）**留在可
#   执行文件里** ⇒ 本库是**纯 harness**（无入口）⇒ 单测链接它时不会出现
#   "两个 `main`" 的链接期撞符号。
# ★ **公共用法要求只有一条**：本目录（`Bench.h` 的所在处）⇒ 消费方
#   （`xn_tests`）写 `#include "Bench.h"` 即可拿到 `xnb::BenchCtx` 等声明。
add_library(xn_bench_harness STATIC
    Bench.cpp
)
target_include_directories(xn_bench_harness
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

# 构型与工具链身份：写进报告的 `#` 元数据块，供 benchgate 判定"同机可比"（13 篇 §6）。
# **编译器带版本号**（如 "GNU-15.2.0"）：13 篇 §6 说"编译器不同只告警"，而
# "不同版本"与"不同编译器"的风险量级不同——带版本才分得清这两者。
# ★ 这三个宏**只有 `Bench.cpp` 用**（`BenchMain.cpp` 不用）⇒ 故挂在**库**上。
target_compile_definitions(xn_bench_harness PRIVATE
    XN_BENCH_BUILD_TYPE="${CMAKE_BUILD_TYPE}"
    XN_BENCH_COMPILER="${CMAKE_CXX_COMPILER_ID}-${CMAKE_CXX_COMPILER_VERSION}"
    XN_BENCH_BUILD_TAG="${CMAKE_BUILD_TYPE}/${CMAKE_CXX_COMPILER_ID}-${CMAKE_CXX_COMPILER_VERSION}")

if(MSVC)
    target_compile_options(xn_bench_harness PRIVATE /W4 /WX /permissive- /Zc:__cplusplus)
else()
    # 与 tests/ 同档的告警集；此处**不需要**反向覆盖 -fno-exceptions：
    # 基准框架不使用异常，它与库层遵守同一纪律。
    target_compile_options(xn_bench_harness PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# ── 3. xn_bench 可执行 ──────────────────────────────────────────────────────
# ★ **只留入口与套件实现**：`Bench.cpp` 的 harness 实现**已归库**（见 §2）⇒
#   本目标**不再编译它** ⇒ 实现只编译一次。
add_executable(xn_bench
    BenchMain.cpp
)

# ★ **链接 harness 库**（不复制实现）：`xnb::RunBench` / `xnb::BenchCtx::Note`
#   等符号由 `xn_bench_harness` 提供。
target_link_libraries(xn_bench PRIVATE xn_bench_harness)

# 按 00 篇 §3 的层序链接；骨架期各层均无实现，基准套件因此全部 MISSING。
target_link_libraries(xn_bench PRIVATE
    xn_core xn_math xn_tool xn_machine xn_geomprep
    xn_motion xn_setup xn_strategy xn_ik xn_sim xn_post xn_plan xn_io)

# 构型与工具链身份：**沿用 §2 的同一组宏**（可执行文件侧也带上，保证
# `BenchMain.cpp` 与库侧看到的是同一份构型事实；宏本身无人使用，属无害冗余）。
target_compile_definitions(xn_bench PRIVATE
    XN_BENCH_BUILD_TYPE="${CMAKE_BUILD_TYPE}"
    XN_BENCH_COMPILER="${CMAKE_CXX_COMPILER_ID}-${CMAKE_CXX_COMPILER_VERSION}"
    XN_BENCH_BUILD_TAG="${CMAKE_BUILD_TYPE}/${CMAKE_CXX_COMPILER_ID}-${CMAKE_CXX_COMPILER_VERSION}")

if(MSVC)
    target_compile_options(xn_bench PRIVATE /W4 /WX /permissive- /Zc:__cplusplus)
else()
    # 与 tests/ 同档的告警集；此处**不需要**反向覆盖 -fno-exceptions：
    # 基准框架不使用异常，它与库层遵守同一纪律。
    target_compile_options(xn_bench PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# ── 4. 构型提示 ────────────────────────────────────────────────────────────
if(XN_BUILD_TYPE_LOWER STREQUAL "release")
    message(STATUS "XN G6：release 构型，xn_bench 的耗时数字具备门禁意义")
else()
    message(STATUS "XN G6：当前构型 '${CMAKE_BUILD_TYPE}' 非 release——"
                   "xn_bench 仍可构建运行（自检用），但耗时数字不作门禁比对"
                   "（这是设计行为，不是失败）")
endif()

# ── 5. CTest 注册 ───────────────────────────────────────────────────────────
# 只在 release 下注册测量项：`--list` 在任何构型下都无意义（不测时间），
# 故统一在 release 注册，避免开发构型下 ctest 多出两条恒过的空项。
if(XN_BUILD_TYPE_LOWER STREQUAL "release")
    add_test(NAME xn_bench_list COMMAND xn_bench --list)
    set_tests_properties(xn_bench_list PROPERTIES LABELS "bench" TIMEOUT 120)
endif()
