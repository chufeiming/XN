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

# ── 2. xn_bench 可执行 ──────────────────────────────────────────────────────
add_executable(xn_bench
    Bench.cpp
    BenchMain.cpp
)

# 按 00 篇 §3 的层序链接；骨架期各层均无实现，基准套件因此全部 MISSING。
target_link_libraries(xn_bench PRIVATE
    xn_core xn_math xn_tool xn_machine xn_geomprep
    xn_motion xn_setup xn_strategy xn_ik xn_sim xn_post xn_plan xn_io)

# 构型与工具链身份：写进报告的 `#` 元数据块，供 benchgate 判定"同机可比"（13 篇 §6）。
# **编译器带版本号**（如 "GNU-15.2.0"）：13 篇 §6 说"编译器不同只告警"，而
# "不同版本"与"不同编译器"的风险量级不同——带版本才分得清这两者。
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

# ── 3. 构型提示 ────────────────────────────────────────────────────────────
if(XN_BUILD_TYPE_LOWER STREQUAL "release")
    message(STATUS "XN G6：release 构型，xn_bench 的耗时数字具备门禁意义")
else()
    message(STATUS "XN G6：当前构型 '${CMAKE_BUILD_TYPE}' 非 release——"
                   "xn_bench 仍可构建运行（自检用），但耗时数字不作门禁比对"
                   "（这是设计行为，不是失败）")
endif()

# ── 4. CTest 注册 ───────────────────────────────────────────────────────────
# 只在 release 下注册测量项：`--list` 在任何构型下都无意义（不测时间），
# 故统一在 release 注册，避免开发构型下 ctest 多出两条恒过的空项。
if(XN_BUILD_TYPE_LOWER STREQUAL "release")
    add_test(NAME xn_bench_list COMMAND xn_bench --list)
    set_tests_properties(xn_bench_list PROPERTIES LABELS "bench" TIMEOUT 120)
endif()