# ── XN 测试目标（G2 门禁）─────────────────────────────────────────────────────
#
# 三层链路（本文件的职责边界）：
#   ① 构建层：把 tests/**/*.cpp 登记进 `xn_tests`（本仓**不用 glob**——漏登记即
#      永不编译，XK 已把这条写进注释）；漏登记另有 Runner 的清单交叉校验兜底。
#   ② 运行层：`xn_tests` 执行自研 Runner，输出 suites/cases/asserts/failed 汇总。
#   ③ 门禁层：经 `add_test` 注册进 CTest，供 `ctest --preset dev` 一把跑。
#
# ⚠️ 与 `cmake/XNGates.cmake` 的关系：本文件**只注册 `xn_tests*` 前缀的测试**，
#   门禁由 XNGates.cmake 注册（`xn_gate_*` 前缀，`LABELS gate`）。前缀不重叠，
#   两边都不重复登记同一件事。执行顺序由根 CMakeLists 的调用次序决定
#   （`add_subdirectory(tests)` 在 `include(cmake/XNGates.cmake)` 之前），
#   故门禁实际排在功能测试之后——该次序由根文件决定，本文件不与之争。

# ── 1. 空层库处理（骨架期）───────────────────────────────────────────────────
#
# ⚠️ **本组一度自带一份占位 TU 机制，已于 2026-10-13 移除**（项目负责人裁决，见
# `txt/XN/23_项目决策记录.md` D-02）：根 `CMakeLists.txt` 的 `xn_add_layer()` 已在
# 无源文件时**自动生成占位 TU**，并顺带编译验证该层公共头。
#
# 两套机制并存不是"冗余但无害"，而是**两个真相来源**：一份在 `tests/CMake/`、
# 一份在根文件；将来层目录调整时只有其中之一被更新，另一个会静默失效或
# 指向不存在的文件（本次就发生过：`XnSkeletonLayers.cmake` 里的占位路径
# `tests/../Placeholder/` 与实际落盘的 `tests/Placeholder/` 不一致，配置直接失败）。
# ⇒ 占位 TU 的生成**只有一个归属**：根 CMakeLists.txt。

# ── 2. xn_tests 可执行 ──────────────────────────────────────────────────────
add_executable(xn_tests
    Framework/Assert.cpp
    Framework/Runner.cpp
    Framework/TestMain.cpp
    Contract/TestEnums.cpp
    Contract/TestLayout.cpp
    Contract/TestMacros.cpp
    Contract/TestSegMap.cpp
    Unit/TestSkeleton.cpp
    Unit/TestCore.cpp
    Unit/TestMath.cpp
    Unit/TestStrategy.cpp
    Unit/TestEntities.cpp
    Unit/TestIk.cpp
    Unit/TestTemplate.cpp
    Unit/TestGeomPrep.cpp
    Unit/TestMotion.cpp
    Unit/TestPost.cpp
    Unit/TestIO.cpp
    Unit/TestProcess.cpp
    Unit/sim/TestSim.cpp
    Unit/geomprep/TestGeomOpsCriteria.cpp
    Unit/sim/TestSimTime.cpp
    Unit/sim/TestSimFacade.cpp
    Unit/sim/TestSimClashFacade.cpp      # ← 新增这一行
    Unit/geomprep/TestStockContour.cpp   # ← W-5 组员 A1：残料分层轮廓 + 角区提取
    Unit/sim/TestRemoveVoxel.cpp         # ← W-5 组员 A2：残料推进体素路径
)

# ── 2.1 bench harness 常驻回归（0.5.0 W-1 · G-03）─────────────────────────
#
# `bench/` 的 harness 此前**只能产出可执行文件** ⇒ `xn_tests` 链接不到它
# ⇒ ⇒ 「给 `xnb::BenchCtx::Note()` 写单测」在拆库之前**根本不可能**
# ⇒ ⇒ `bench/CMakeLists.txt` 把它拆成了库目标 `xn_bench_harness`
# ⇒ ⇒ 本块只做「把那个库**链接**进测试目标」⇒ **不复制实现**。
#
# ★ 守卫用 `XN_BUILD_BENCH`（**不是** `if(TARGET xn_bench_harness)`）：
#   `add_subdirectory(bench)` 排在 `add_subdirectory(tests)` **之后**
#   ⇒ ⇒ 库目标在本文件被处理时**还不存在** ⇒ `if(TARGET …)` 恒假 ⇒
#   ⇒ 用它守卫会让本块**静默失效**（测试源不被登记 ⇒ 用例永不运行
#   ⇒ ⇒ 门禁**看不见**它 ⇒ 「门禁不见了」比「门禁红了」更危险）。
# ★ CMake 的**目标名在 generate 期解析** ⇒ 此处链接「后面才定义」的目标是合法的
#   （已实测：Dev 与 Release 两构型 configure ＋ build 均通过）。
if(XN_BUILD_BENCH)
    target_sources(xn_tests PRIVATE Unit/bench/TestBenchHarness.cpp)
    target_link_libraries(xn_tests PRIVATE xn_bench_harness)
endif()


# 按 00 篇 §3 的层序链接（xn_io 依赖全栈，其余由 target 依赖图保证次序）。
target_link_libraries(xn_tests PRIVATE
    xn_core xn_math xn_tool xn_machine xn_geomprep
    xn_motion xn_setup xn_strategy xn_ik xn_sim xn_post xn_plan xn_io)

target_include_directories(xn_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")

# ── 3. 测试层是全仓唯一的例外层：允许异常（01 篇 §1.3 G1 条款）───────────────
#
# 为什么必须显式写在这里：`xn_flags`（根文件）对**所有**非 MSVC 目标加了
# `-fno-exceptions -fno-rtti`，而层库是 `PUBLIC` 链接 xn_flags 的 ⇒ 本目标
# 会**继承**这两个开关。因此"测试层允许异常"不可能靠"什么都不做"达成，必须
# 显式反向覆盖（本目标的编译选项排在接口库选项之后，后者被覆盖）。
#
# 允许异常的**具体用途**只有一个：`XN_REQUIRE_*` 失败时抛 `RequireAbort`
# 从任意深度回到用例入口（见 Framework/Assert.h 文件头）。该信号只在测试层
# 抛出、只在 Runner 捕获，不进入任何被测代码。
if(MSVC)
    target_compile_options(xn_tests PRIVATE /W4 /WX /permissive- /Zc:__cplusplus /EHsc)
else()
    target_compile_options(xn_tests PRIVATE
        -Wall -Wextra -Wpedantic -Werror
        -fexceptions    # 覆盖 xn_flags 的 -fno-exceptions（测试层例外条款）
        -frtti)         # 同上；为将来需要 dynamic_cast 的生态用例留口
endif()

# ── 4. CTest 注册（G2）───────────────────────────────────────────────────────
# 主项：全量运行。它是 G2 的判定入口——退出码非 0 即门禁红。
add_test(NAME xn_tests COMMAND xn_tests)
set_tests_properties(xn_tests PROPERTIES LABELS "unit" TIMEOUT 600)

# 自检项：证明 Runner 确实链接进二进制、注册表非空、且清单自洽。
# 若缺此项，`xn_tests` 在"零用例"时也可能返回 0（框架整体失效与全绿不可区分），
# 而 `xn_tests --list` 在注册表为空时返回非 0，正好把这条差别钉死。
add_test(NAME xn_tests_list COMMAND xn_tests --list)
set_tests_properties(xn_tests_list PROPERTIES LABELS "unit" TIMEOUT 60)

# ── 5. GoogleTest 生态兼容运行器（可选；显式 -DXN_WITH_GTEST=ON 才启用）───────
#
# 为什么 GTest 不进核心断言体系（16 篇 §3 目录说明原话："gtest 需异常，故不入
# 核心断言体系"）：① GTest 的 ASSERT_ 语义是"首条失败即终止本用例"，与本仓
# "红着继续跑完、一并看到全部缺陷"的诊断要求相反，且会让后续断言**不再计数**；
# ② EXPECT_ 不暴露可直接求和的计数，G2 的"断言总数是进度事实源"无法成立；
# ③ 它需要异常与 RTTI，与核心层的 `-fno-exceptions -fno-rtti` 正面冲突。
# ⇒ 它的定位是"给第三方/生态用例一个可落地的入口"，不是本仓的断言底座。
if(XN_WITH_GTEST)
    find_package(GTest QUIET)
    if(GTest_FOUND)
        add_executable(xn_tests_gtest GTest/TestSmoke.cpp)
        # GTest 依赖 RTTI 与异常，直接链接 xn_flags 后再反向覆盖，与 xn_tests 同理。
        target_link_libraries(xn_tests_gtest PRIVATE xn_core GTest::gtest GTest::gtest_main)
        target_include_directories(xn_tests_gtest PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
        if(MSVC)
            target_compile_options(xn_tests_gtest PRIVATE /W4 /EHsc)
        else()
            target_compile_options(xn_tests_gtest PRIVATE -Wall -Wextra -Werror -fexceptions -frtti)
        endif()
        add_test(NAME xn_tests_gtest COMMAND xn_tests_gtest)
        set_tests_properties(xn_tests_gtest PROPERTIES LABELS "gtest" TIMEOUT 300)
        message(STATUS "XN: GTest 生态兼容运行器已注册（仅冒烟，不承担 G2 断言计数）")
    else()
        # 未找到即如实跳过并打印——不静默（XNGates.cmake 纪律 ③ 的同款要求）。
        message(STATUS
            "XN: 显式启用了 -DXN_WITH_GTEST=ON，但未找到 GTest 包；"
            "生态兼容运行器未注册（核心断言体系不受影响，如实跳过）")
    endif()
else()
    message(STATUS "XN: GTest 生态兼容运行器未启用（默认 OFF；需要时显式 -DXN_WITH_GTEST=ON）")
endif()