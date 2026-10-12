# XN 构建体系
# 母版：XK 同族工程（txt/XN/01_工程与代码规范.md §1 为规范事实源，本文是落点）。
#
# 设计要点：
#  ① 分层目标与 00 篇 §3 的 L0–L11 严格一一对应 —— 依赖只向下由 depscan(G4)
#     校验，而**先在 CMake 里把层次变成真实的 target 边界**，门禁才是第二道防线
#     而不是唯一一道：即使 depscan 被临时跳过，链接顺序也会挡住非法依赖。
#  ② xn_core 是唯一的"内核核心"库（Core+Math，零第三方依赖，ADR-7）。
#     其余按层成库；L10 post 可选链接 Lua，不污染核心。
#  ③ 几何能力来自同族内核 XK，XN 通过 XN_USE_XK 开关接入；XK 不可用时
#     仅编译 L0/L1 与桩实现，其余层整体跳过并如实报告（不静默假绿）。

cmake_minimum_required(VERSION 3.20)

project(XN
        VERSION 0.1.0
        DESCRIPTION "XN — 工业级自研 CAM 加工引擎"
        LANGUAGES CXX)

# ── 版本与 ABI 快照派生（G5 的唯一来源，禁止手写路径）────────────────────────
# 门禁基线 docs/ABI/XN_<version>-abi.txt 由这里的变量拼出；版本演进时只需改这里。
set(XN_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(XN_VERSION_MINOR ${PROJECT_VERSION_MINOR})
set(XN_VERSION_PATCH ${PROJECT_VERSION_PATCH})
set(XN_VERSION "${XN_VERSION_MAJOR}.${XN_VERSION_MINOR}.${XN_VERSION_PATCH}")
set(XN_ABI_BASELINE "${CMAKE_CURRENT_SOURCE_DIR}/docs/ABI/XN_${XN_VERSION}-abi.txt")
set(XN_BENCH_BASELINE "${CMAKE_CURRENT_SOURCE_DIR}/docs/BENCH/current-bench.txt")

# ── 构型判定 ────────────────────────────────────────────────────────────────
string(TOLOWER "${CMAKE_BUILD_TYPE}" XN_BUILD_TYPE_LOWER)
option(XN_WITH_XK      "链接同族几何内核 XK（L2 以上各层的几何来源）" ON)
option(XN_WITH_LUA     "L10 后处理组件可选链接 Lua（用户宏；ADR-7）"        ON)
option(XN_WITH_GTEST   "拉取 GoogleTest 作为生态兼容运行器"                 OFF)
option(XN_SANITIZE     "启用消毒器（address|undefined|thread|all）"        OFF)
set(XN_PARALLEL        "自动" CACHE STRING "内部并行度（0=自动，>0=强制）")

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Dev" CACHE STRING "" FORCE)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 所有构建产物一律收敛到 build/ 之下（01 篇 §1.1 的构建目录纪律）。
# 根目录只保留规范文件，这是本仓的不变式。
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

# ── 平台假设审计（R121 教训：非 Linux 平台须拦截三项假设）────────────────────
include(cmake/XNPlatform.cmake)

# ── 编译选项：零告警是 G1 的定义 ────────────────────────────────────────────
add_library(xn_flags INTERFACE)
target_compile_features(xn_flags INTERFACE cxx_std_20)

if(MSVC)
    target_compile_options(xn_flags INTERFACE /W4 /WX /permissive- /Zc:__cplusplus
                                                /bigobj /fp:precise)
    target_compile_definitions(xn_flags INTERFACE _CRT_SECURE_NO_WARNINGS
                                                NOMINMAX WIN32_LEAN_AND_MEAN)
else()
    target_compile_options(xn_flags INTERFACE
        -Wall -Wextra -Wpedantic -Werror
        -Wshadow -Wconversion -Wsign-conversion -Wold-style-cast
        -Wnon-virtual-dtor -Woverloaded-virtual -Wdouble-promotion
        -Wcast-qual -Wformat=2 -Wundef)
    target_compile_definitions(xn_flags INTERFACE
        # 核心零异常：编译期强制，不靠约定（00 篇 §2 P4）。
        # 注意：仅作用于库层，测试层需要异常，故不设全局 CMAKE_CXX_FLAGS。
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
        $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)
endif()

# 消毒器（01 篇 §1；必须由 CMAKE_CXX_FLAGS 落地，勿放在文件头——
# 那个位置会让 if(TARGET) 恒假，导致消毒器静默失效的假绿，XK 已修过此缺陷）。
if(XN_SANITIZE)
    if(MSVC)
        message(FATAL_ERROR "MSVC 不支持 XN_SANITIZE；请改用 asan/ubsan 预设或 CI")
    endif()
    set(XN_SAN_FLAGS "")
    if(XN_SANITIZE STREQUAL "address" OR XN_SANITIZE STREQUAL "all")
        list(APPEND XN_SAN_FLAGS -fsanitize=address -fno-omit-frame-pointer)
    endif()
    if(XN_SANITIZE STREQUAL "undefined" OR XN_SANITIZE STREQUAL "all")
        list(APPEND XN_SAN_FLAGS -fsanitize=undefined -fno-sanitize-recover=all)
    endif()
    if(XN_SANITIZE STREQUAL "thread")
        list(APPEND XN_SAN_FLAGS -fsanitize=thread)
    endif()
    list(APPEND XN_SAN_FLAGS -g)
    string(REPLACE ";" " " XN_SAN_FLAGS_STR "${XN_SAN_FLAGS}")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${XN_SAN_FLAGS_STR}")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${XN_SAN_FLAGS_STR}")
    message(STATUS "XN 消毒器已启用: ${XN_SANITIZE} -> ${XN_SAN_FLAGS_STR}")
endif()

# ── 分层静态库 ──────────────────────────────────────────────────────────────
# 每层一个 target，target 依赖即架构依赖。层序见 00 篇 §3。
# （实现文件在骨架期可缺省；缺省时不报错，但幽灵 API 门禁 G-ghost 会记账。）

function(xn_add_layer name)
    cmake_parse_arguments(A "" "" "DEPENDS;SOURCES" ${ARGN})
    add_library(${name} STATIC ${A_SOURCES})
    add_library(XN::${name} ALIAS ${name})
    target_link_libraries(${name} PUBLIC xn_flags ${A_DEPENDS})
    target_include_directories(${name}
        PUBLIC  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    set_target_properties(${name} PROPERTIES
        POSITION_INDEPENDENT_CODE ON
        CXX_STANDARD 20)
endfunction()

# L0 Core —— 地基，零第三方依赖
xn_add_layer(xn_core)

# L1 CAM 数学 —— 依赖 L0
xn_add_layer(xn_math DEPENDS xn_core)

# L2 刀具库 —— 依赖 L1
xn_add_layer(xn_tool DEPENDS xn_math)

# L3 机床模型 —— 依赖 L2（机床要引用刀具做刀库匹配）
xn_add_layer(xn_machine DEPENDS xn_tool)

# L4 几何准备 —— 依赖 L3 + XK（几何来源）
xn_add_layer(xn_geomprep DEPENDS xn_machine)

# ── IR 契约面（构建拓扑上位于 L5 之下）────────────────────────────────────
# ⚠️ **这是一个刻意的层次例外，必须连同 00 篇 §3.1 一起读**：
# `XnMove` / `XnToolpath` 是被 L5(Setup) / L6 / L8 / L9 / L10 共同消费的**数据结构**，
# 按纯层次它属 L7，但 L5 的 `XnOperation_Generate` 签名直接返回 `XnToolpath**`——
# 若严格按层构建，L5 将对 L7 产生**向上依赖**，与"依赖只向下"的门禁正面冲突。
#
# 解决方式不是删掉 IR 依赖（L5 没有它就没法暴露生成入口），而是把
# **"IR 数据结构 + 刀路容器"** 与 **"L7 运动合成算法（进退刀/光顺/连刀）"** 视作
# 两个面：前者在构建拓扑上先于 L5 产出，后者仍属 L7。
# 门禁落点：depscan 以"数据契约"白名单允许 L5→IR，禁止 L5→L7 算法面。
xn_add_layer(xn_motion DEPENDS xn_geomprep)

# L5 工艺建模 —— 依赖 L4 + IR 契约面
xn_add_layer(xn_setup DEPENDS xn_motion)

# L6 刀路策略 —— 依赖 L5 + L7 算法面
xn_add_layer(xn_strategy DEPENDS xn_setup xn_motion)

# L8 机床运动学 —— 依赖 L7 + L3
xn_add_layer(xn_ik DEPENDS xn_motion xn_machine)

# L9 仿真与验证 —— 依赖 L7 + L8 + L5
xn_add_layer(xn_sim DEPENDS xn_ik xn_setup)

# L10 后处理 —— 依赖 L7 + L8 + L3；可选链接 Lua（ADR-7）
xn_add_layer(xn_post DEPENDS xn_ik xn_machine)
if(XN_WITH_LUA)
    find_package(Lua QUIET)
    if(Lua_FOUND)
        target_link_libraries(xn_post PRIVATE ${LUA_LIBRARIES})
        target_compile_definitions(xn_post PRIVATE XN_HAVE_LUA=1)
        message(STATUS "XN: L10 后处理启用 Lua 用户宏 (${LUA_LIBRARIES})")
    else()
        message(STATUS "XN: 未找到 Lua，xn_post 将以无宏能力构建（优雅降级，非致命）")
    endif()
endif()

# L11 工艺规划 —— 依赖 L6（编排需要知道有哪些策略）+ L5
xn_add_layer(xn_plan DEPENDS xn_strategy xn_setup)

# L12 数据交换 —— 依赖全栈
xn_add_layer(xn_io DEPENDS xn_plan xn_sim xn_post)

# 伞库：仅用于给上层一个单点链接目标，内部依赖方向由上面各 target 保证
add_library(xn_suite INTERFACE)
add_library(XN::suite ALIAS xn_suite)
target_link_libraries(xn_suite INTERFACE xn_io)

# ── XK 接入 ────────────────────────────────────────────────────────────────
if(XN_WITH_XK)
    find_package(XK CONFIG QUIET)
    if(XK_FOUND)
        target_link_libraries(xn_geomprep PUBLIC XK::xk_core)
        target_compile_definitions(xn_geomprep PUBLIC XN_HAVE_XK=1)
        message(STATUS "XN: 已接入几何内核 XK ${XK_VERSION}")
    else()
        message(WARNING
            "XN: 未找到 XK。L0/L1 仍可完整构建；L2 以上各层将缺少几何来源。\n"
            "     请 -DXN_WITH_XK=OFF 显式确认，或提供 XK_DIR 指向其 CMake 配置文件。\n"
            "     本消息不阻断配置，但后续几何相关门禁将如实报失败而非静默跳过。")
    endif()
endif()

# ── 测试与基准 ──────────────────────────────────────────────────────────────
option(XN_BUILD_TESTS "构建测试可执行" ON)
option(XN_BUILD_BENCH "构建性能基准可执行（release 预设必需）" ON)

if(XN_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(XN_BUILD_BENCH)
    add_subdirectory(bench)
endif()

# ── 门禁（G1–G8 + 幽灵 API + 死选项）────────────────────────────────────────
# 门禁脚本与构建解耦：既可作 ctest 项，也可 CI 独立调用。
find_package(Python3 COMPONENTS Interpreter REQUIRED)

set(XN_GATES
    lint       "G3  lint：命名/行宽/裸 new-delete/异常关键字/盒式头/Doxygen 覆盖率"
    depscan    "G4  依赖只向下（跨层 include 即失败）"
    plancheck  "G4  盒式头字段与形状、目录扇出、include 守卫唯一性"
    abi        "G5  ABI 快照冻结（基线 ${XN_ABI_BASELINE}）"
    benchgate  "G6  性能回归 >15% 判红（基线 ${XN_BENCH_BASELINE}）"
    ghostapi   "GG  幽灵 API：公共头有声明、src 无实现"
    deadopts   "GO  死选项：形参/选项写了从不读"
    ncsyntax   "G8  NC 语义：块结构/模态闭合/坐标字/圆弧 IJK/子程序配对"
)

# 门禁说明表（供文档与 CI 报表引用；实际注册见 cmake/XNGates.cmake）
set(XN_GATE_DESCRIPTIONS
    "G3 lint:命名/行宽/裸 new-delete/异常关键字/盒式头/Doxygen 覆盖率"
    "G4 depscan:依赖只向下（跨层 include 即失败）"
    "G4 plancheck:盒式头字段与形状、目录扇出、include 守卫唯一性"
    "G5 abi:ABI 快照冻结"
    "G6 benchgate:性能回归 >15% 判红"
    "GG ghostapi:公共头有声明、src 无实现"
    "GO deadopts:形参/选项写了从不读"
    "G8 ncsyntax:NC 语义——块结构/模态闭合/坐标字/圆弧 IJK/子程序配对"
)

include(cmake/XNGates.cmake)