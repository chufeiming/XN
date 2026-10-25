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
#
# 变更:
#  2026-10-21  rev1  （W136 / D-169 ④）门禁清单新增两项并同步
#      本文件的门禁说明表：
#      `contract_check`（契约交叉校验主判据）与 `contract_check_selftest`
#      （判据自测，鉴别力护栏）⇒ 实际注册见 `cmake/XNGates.cmake`。
#      ⇒ **`VERSION` 行未动**（0.2.0 ⇒ `XN_ABI_BASELINE` 路径不变 ⇒ ABI 基线不被摘除，
#      D-161 ② 的「改名基线 ⇒ 门禁静默消失」这条坑未被触及）。

cmake_minimum_required(VERSION 3.20)

project(XN
        VERSION 0.6.0
        DESCRIPTION "XN — 工业级自研 CAM 加工引擎"
        LANGUAGES CXX)

# ── 版本与 ABI 快照派生（G5 的唯一来源，禁止手写路径）────────────────────────
# 门禁基线 docs/ABI/XN_<version>-abi.txt 由这里的变量拼出；版本演进时只需改这里。
set(XN_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(XN_VERSION_MINOR ${PROJECT_VERSION_MINOR})
set(XN_VERSION_PATCH ${PROJECT_VERSION_PATCH})
set(XN_VERSION "${XN_VERSION_MAJOR}.${XN_VERSION_MINOR}.${XN_VERSION_PATCH}")
set(XN_ABI_BASELINE "${CMAKE_CURRENT_SOURCE_DIR}/docs/ABI/XN_${XN_VERSION}-abi.txt")
# G6 性能门禁的基线：**JSON**（`tools/benchgate.py` 只认 `schema: xn-bench-baseline/1`）。
# ⚠️ 原先指向 `docs/BENCH/current-bench.txt`（一份 txt 模板）⇒ 门禁在 release 下**照常注册**
#    （注册条件只是「文件存在」）却**读不了基线** ⇒ 必然 rc=2 判红（D-215 ②）。
#    那份模板是**死设计分支**：它自称由 `benchgate.py --accept` 写入，而**该参数并不存在**
#    （工具只有 `--write-baseline`）⇒ 已删除 ⇒ **机器可读的基线只留一个来源**。
set(XN_BENCH_BASELINE "${CMAKE_CURRENT_SOURCE_DIR}/docs/BENCH/baseline-medium.json")

# ── 构型判定 ────────────────────────────────────────────────────────────────
string(TOLOWER "${CMAKE_BUILD_TYPE}" XN_BUILD_TYPE_LOWER)
option(XN_WITH_XK      "链接同族几何内核 XK（L2 以上各层的几何来源）" OFF)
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
#
# ⚠️ **拆成两个接口库**（2026-10-13 修正）：原先只有一个 `xn_flags`，它 PUBLIC 地
# 同时带"告警开关"与"-fno-exceptions/-fno-rtti"。测试层需要异常（01 篇 §1.3 的
# 唯一例外条款），于是尝试在 `xn_tests` 上追加 `-fexceptions` —— **无效**：
# CMake 把**接口库（INTERFACE）的选项排在目标自身选项之后**，`-fno-exceptions`
# 后到并生效，追加的 `-fexceptions` 被覆盖。
# ⇒ 正确解法：告警与语言模式**分离成两个接口目标**，各目标只链它应得的那个。
#    依赖传递选项"追加"是假解药，"换来源"才是。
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
        _CRT_SECURE_NO_WARNINGS NOMINMAX WIN32_LEAN_AND_MEAN)
endif()

# 库层专用：告警 + 核心零异常零 RTTI（00 篇 §2 P4）
add_library(xn_flags_strict INTERFACE)
target_link_libraries(xn_flags_strict INTERFACE xn_flags)
if(NOT MSVC)
    target_compile_options(xn_flags_strict INTERFACE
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
#
# ⚠️ **骨架期的两处特殊处理**（本函数内已内聚，勿在别处重复实现）：
#
# ① **无源文件时自动生成占位 TU**（骨架期 `src/` 全空）。
#    直接 `add_library(... STATIC)` 空列表会让 CMake 在 generate 阶段**硬失败**
#    （"No SOURCES given to target"）——对一个"契约已冻结、实现未开工"的仓库，
#    这意味着连 `cmake -S . -B build` 都跑不过，新人第一条命令就红。
#    占位 TU 落在构建目录而非仓库内，理由：占位是**构建期事实**而非源码事实，
#    放进 `src/` 会让"哪些层还没实现"这件事在源码树里显得像已实现。
#    占位 TU 会 `#include` 该层的全部公共头——于是骨架期也能**编译验证契约**。
# ② **公共头自包含检查**：对 `include/XN/` 下每个头生成一个**只 include 该头**的 TU，
#    编成 `xn_headercheck` 静态库。
#    这是"接口先行"的兑现装置：头若漏了 include、依赖了别人的传递包含，
#    在这里就会当场编译失败——而不是等到某个下游模块在**别的编译器**下炸。
#    XK 曾因依赖 clang+libstdc++ 不再传递传递头而踩过同一类坑（见 Status.h 的注记）。
set(XN_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/gen")
file(MAKE_DIRECTORY "${XN_GEN_DIR}")

# 生成占位 TU：include 该层全部公共头 + 提供一个外部链接符号避免 -Wunused
function(xn_make_skeleton_tu layer dir)
    set(_tu "${XN_GEN_DIR}/skel_${layer}.cpp")
    file(WRITE "${_tu}"
"/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   ${layer}_skeleton.cpp   （**构建期自动生成，请勿编辑/提交**）
 *  模块:   ${dir}
 *  职责:   骨架期占位翻译单元：使空的 ${layer} 静态库可生成
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件不是实现**。`src/` 为空时 CMake 无法生成空静态库（generate 阶段
 *      硬失败 \"No SOURCES given to target\"），故由构建期生成占位 TU。
 *
 *      它有一项**真实职责**：include 本层全部公共头。骨架期没有实现，
 *      但契约头仍必须能编译——这是接口先行在无实现阶段唯一还能兑现的门禁。
 *      头若缺 include、依赖传递包含、或用了未声明的标识符，在此即失败。
 *------------------------------------------------------------------------------
 *  依赖:   仅本层公共头
 *  导出:   xn_${layer}_skeleton_tu（仅用于令 TU 有外部链接定义，抑制未用告警）
 *  不变量: 本文件不得包含任何实现逻辑
 *  线程:   immutable
 *------------------------------------------------------------------------------
 *  变更:
 *      （自动生成，无变更记录）
 *============================================================================*/
")
    file(GLOB _hdrs CONFIGURE_DEPENDS
         "${CMAKE_CURRENT_SOURCE_DIR}/include/XN/${dir}/*.h")
    foreach(_h IN LISTS _hdrs)
        # 基准必须是 include/（编译器 -I 指到这里），不是 include/XN/。
        # 否则会生成 `#include "Math/Pos.h"` 而编译器去找 include/Math/Pos.h —— 找不到。
        # 2026-10-13 首次真实编译时踩到：契约头自身写的是 "XN/..." 前缀形式，
        # 占位 TU 必须与之同构。
        file(RELATIVE_PATH _r "${CMAKE_CURRENT_SOURCE_DIR}/include" "${_h}")
        string(REPLACE "\\" "/" _r "${_r}")
        file(APPEND "${_tu}" "#include \"${_r}\"\n")
    endforeach()
    if(NOT _hdrs)
        file(APPEND "${_tu}" "/* 本层尚无公共头 */\n")
    endif()
    file(APPEND "${_tu}"
"\n/* 外部链接符号：避免空 TU 在 -Werror 下触发未用告警 */\nextern \"C\" int xn_${layer}_skeleton_tu(void);\nextern \"C\" int xn_${layer}_skeleton_tu(void) { return 0; }\n")
    set(_tu "${_tu}" PARENT_SCOPE)
endfunction()

function(xn_add_layer name)
    cmake_parse_arguments(A "" "DIR" "DEPENDS;SOURCES" ${ARGN})

    if(NOT A_DIR)
        string(REGEX REPLACE "^xn_" "" _dir "${name}")
        # xn_geomprep -> GeomPrep ; xn_core -> Core
        string(SUBSTRING "${_dir}" 0 1 _p1)
        string(SUBSTRING "${_dir}" 1 -1 _rest)
        set(A_DIR "${_p1}${_rest}")
    endif()

    # 源文件来自 src/<Dir>/；骨架期为空
    if(NOT A_SOURCES)
        # ⚠️ **必须带 CONFIGURE_DEPENDS**（rev2，2026-10-13 负责人修正）。
        # 无参 `file(GLOB)` 只在**配置期**求值一次 ⇒ 新增的源文件/头文件在
        # 增量构建里**根本不会进编译**，于是"新头自动获得编译期验证"这个
        # 承诺（D-09）在增量场景下是**假的**：头写错了，要等到有人手工
        # 重新 configure 或 CI 全新配置才暴露。
        # `CONFIGURE_DEPENDS` 让构建系统每次构建前重扫目录，代价可忽略。
        file(GLOB_RECURSE _found CONFIGURE_DEPENDS
             "${CMAKE_CURRENT_SOURCE_DIR}/src/${A_DIR}/*.cpp")
        set(A_SOURCES ${_found})
    endif()

    if(NOT A_SOURCES)
        xn_make_skeleton_tu("${name}" "${A_DIR}")
        list(APPEND A_SOURCES "${_tu}")
        message(STATUS "XN: ${name} 暂无实现，生成骨架占位 TU（并编译验证 ${A_DIR} 的公共头）")
    endif()

    add_library(${name} STATIC ${A_SOURCES})
    add_library(XN::${name} ALIAS ${name})
    # 严格标志走 **PRIVATE**：层库自身必须零异常零 RTTI，但其消费者（尤其测试层，01 篇 §1.3
    # 的唯一例外层）必须能覆盖语言模式。接口库选项排在目标自身之后，PUBLIC 会让
    # -fno-exceptions 压过测试层追加的 -fexceptions。
    target_link_libraries(${name} PUBLIC ${A_DEPENDS})
    target_link_libraries(${name} PRIVATE xn_flags_strict)
    target_include_directories(${name}
        PUBLIC  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    set_target_properties(${name} PROPERTIES
        POSITION_INDEPENDENT_CODE ON
        CXX_STANDARD 20)
endfunction()

# ── 公共头自包含检查 ────────────────────────────────────────────────────────
# 每个公共头生成一个"只 include 它自己"的 TU ⇒ 验证头可独立编译。
# 违反时（缺 include / 依赖传递包含 / 未声明标识符）在此编译失败。
set(_hc_sources "")
# 同上：CONFIGURE_DEPENDS —— 新增公共头必须**立刻**进入自包含检查，
# 否则"头自包含检查"这个门禁会随时间越来越不完整（新增的头永远不被检）。
file(GLOB_RECURSE XN_ALL_HDRS CONFIGURE_DEPENDS
     "${CMAKE_CURRENT_SOURCE_DIR}/include/XN/*.h")
list(SORT XN_ALL_HDRS)
foreach(_h IN LISTS XN_ALL_HDRS)
    file(RELATIVE_PATH _rel "${CMAKE_CURRENT_SOURCE_DIR}/include" "${_h}")
    string(REPLACE "\\" "/" _rel "${_rel}")
    get_filename_component(_stem "${_rel}" NAME_WE)
    get_filename_component(_dird "${_rel}" DIRECTORY)
    string(REPLACE "/" "_" _tag "${_dird}")
    set(_tu "${XN_GEN_DIR}/hc_${_tag}_${_stem}.cpp")
    file(WRITE "${_tu}"
"/* 头自包含检查 TU（**构建期自动生成，请勿编辑/提交**）
 * 只 include 单个头，验证它能独立编译：不依赖任何其它头的传递包含。
 * 见 CMakeLists.txt 的「公共头自包含检查」段。 */
#include \"${_rel}\"
")
    list(APPEND _hc_sources "${_tu}")
endforeach()

if(_hc_sources)
    add_library(xn_headercheck STATIC ${_hc_sources})
    target_link_libraries(xn_headercheck PUBLIC xn_flags_strict)
    target_include_directories(xn_headercheck
        PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
    set_target_properties(xn_headercheck PROPERTIES CXX_STANDARD 20)
    message(STATUS "XN: 公共头自包含检查已启用（${CMAKE_CURRENT_SOURCE_DIR} 下共 $ENV{XN_HDR_COUNT} 个头）")
    list(LENGTH XN_ALL_HDRS _n)
    message(STATUS "XN: 头自包含检查 TU 数量 = ${_n}")
endif()

# L0 Core —— 地基，零第三方依赖
xn_add_layer(xn_core DIR Core)

# L1 CAM 数学 —— 依赖 L0
xn_add_layer(xn_math DIR Math DEPENDS xn_core)

# L2 刀具库 —— 依赖 L1
xn_add_layer(xn_tool DIR Tool DEPENDS xn_math)

# L3 机床模型 —— 依赖 L2（机床要引用刀具做刀库匹配）
xn_add_layer(xn_machine DIR Machine DEPENDS xn_tool)

# L4 几何准备 —— 依赖 L3 + XK（几何来源）
xn_add_layer(xn_geomprep DIR GeomPrep DEPENDS xn_machine)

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
xn_add_layer(xn_motion DIR Motion DEPENDS xn_geomprep)

# L5 工艺建模 —— 依赖 L4 + IR 契约面
xn_add_layer(xn_setup DIR Setup DEPENDS xn_motion)

# ── L6 策略族清单（构建期生成；**新增族只加一个 .cpp**） ─────────────────────
#
# **为什么必须有它（不是"图方便的便利"）**：静态库链接时，**无人引用的目标文件
# 会被链接器丢弃**（实测见 build/_lead/w260_retention.sh：未被引用的目标文件
# 根本不进二进制，其静态初始化器从不执行）。若核心不再逐个引用族的符号，族实现
# 就会**静默消失** ⇒ "族自己在静态初始化时登记"这类设计在本仓的构建形态下
# **不可用**（族文件没进二进制 ⇒ 登记函数从未执行）。
# ⇒ 由构建期扫描 src/Strategy/families/*.cpp 生成一张"族锚点表"，核心只引用
#    这张表的**一个**符号 ⇒ 族实现被**强制拉进链接**，且核心**不持有族清单**
#    ⇒ 21 篇 §5.5"新增策略不需要改核心"兑现。
#
# **本段是通用规则，不含任何族专属内容**：新增一个族 = 在 families/ 下加一个
# .cpp（src/ 已被自动 GLOB 收集）⇒ 既不改核心，也**不改本文件**。
#
# **表函数带容量形参（W279）**：锚点表函数**只写 min(项数, 容量) 项**、返回**真实
# 项数** ⇒ 调用方的缓冲区**不可能**被写过界；族数超容量时由调用方**显式失败**
# （XN_OVERFLOW），**不静默截断**（W275 实测：族数 ≥ 65 时旧写法会把 65 项写进
# 64 项的栈数组 ⇒ 栈缓冲区越界写）。
set(_xn_fam_glob "${CMAKE_CURRENT_SOURCE_DIR}/src/Strategy/families/*.cpp")
file(GLOB_RECURSE _xn_fam_src CONFIGURE_DEPENDS "${_xn_fam_glob}")
list(SORT _xn_fam_src)                   # 文件名字母序 ⇒ 生成物稳定（可复现构建）
set(_xn_fam_tu "${XN_GEN_DIR}/strategy_families.cpp")
set(_xn_fam_txt
"/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   strategy_families.cpp   （**构建期自动生成，请勿编辑/提交**）
 *  模块:   strategy（L6 刀路策略） / registry（策略注册表的族清单）
 *  职责:   列出全部策略族的登记锚点 ⇒ 核心据此把族实现拉进链接并逐个登记
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      本文件由 CMake 扫描 families 目录下的族实现 .cpp 生成（见 CMakeLists.txt
 *      的\"L6 策略族清单\"段）⇒ **新增一个族只需加一个 .cpp**：既不改核心
 *      （src/Strategy/Strategy.cpp），也不改构建脚本。
 *      锚点表存在的**构建学理由**：静态库链接时无人引用的目标文件会被链接器
 *      丢弃 ⇒ 核心必须引用**每个**族一次，族实现才不会静默消失。
 *      表函数**带容量形参**：只写 min(项数, 容量) 项、返回**真实项数**
 *      ⇒ 调用方的缓冲区**不可能**被写过界（族数超容量时由调用方显式失败）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status
 *  导出:   XnStratFamilyTable
 *  不变量: 锚点表项数 = families/ 下的族文件数；每项对应一个族的登记锚点；
 *          写入项数 ≤ 容量（返回的项数是**真实项数**，可大于容量）
 *  线程:   immutable（只读表）
 *------------------------------------------------------------------------------
 *  变更:
 *      （自动生成，无变更记录）
 *============================================================================*/
#include \"XN/Core/Status.h\"

typedef XnStatus (*XnStratFamilyAnchor)(void);

")
foreach(_f IN LISTS _xn_fam_src)
  get_filename_component(_stem "${_f}" NAME_WE)
  string(APPEND _xn_fam_txt "extern \"C\" XnStatus XnStratFamily_${_stem}(void);\n")
endforeach()
string(APPEND _xn_fam_txt "\nstatic const XnStratFamilyAnchor s_xn_family_anchors[] = {\n")
if(_xn_fam_src)
  foreach(_f IN LISTS _xn_fam_src)
    get_filename_component(_stem "${_f}" NAME_WE)
    string(APPEND _xn_fam_txt "    &XnStratFamily_${_stem},\n")
  endforeach()
else()
  string(APPEND _xn_fam_txt "    nullptr,   /* 族目录为空：占位（核心会判 XN_STRAT_FAULT） */\n")
endif()
string(APPEND _xn_fam_txt
"};\n\nextern \"C\" int32_t XnStratFamilyTable(XnStratFamilyAnchor* out, int32_t cap)\n{\n    const int32_t n = static_cast<int32_t>(sizeof(s_xn_family_anchors) / sizeof(s_xn_family_anchors[0]));\n    const int32_t m = (cap < n) ? cap : n;   /* written items <= cap: never overruns */\n    if (out != nullptr && m > 0) {\n        for (int32_t i = 0; i < m; ++i) {\n            out[i] = s_xn_family_anchors[i];\n        }\n    }\n    return n;   /* real item count (may exceed cap) */\n}\n")
file(WRITE "${_xn_fam_tu}" "${_xn_fam_txt}")

# L6 刀路策略 —— 依赖 L5 + L7 算法面
xn_add_layer(xn_strategy DIR Strategy DEPENDS xn_setup xn_motion)
# 族锚点表（构建期生成）并入 L6 静态库 ⇒ 核心引用它一次，族实现即被拉进链接。
target_sources(xn_strategy PRIVATE "${_xn_fam_tu}")

# L8 机床运动学 —— 依赖 L7 + L3
xn_add_layer(xn_ik DIR IK DEPENDS xn_motion xn_machine)

# L9 仿真与验证 —— 依赖 L7 + L8 + L5
xn_add_layer(xn_sim DIR Sim DEPENDS xn_ik xn_setup)

# L10 后处理 —— 依赖 L7 + L8 + L3；可选链接 Lua（ADR-7）
xn_add_layer(xn_post DIR Post DEPENDS xn_ik xn_machine)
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
xn_add_layer(xn_plan DIR Plan DEPENDS xn_strategy xn_setup)

# L12 数据交换 —— 依赖全栈
xn_add_layer(xn_io DIR IO DEPENDS xn_plan xn_sim xn_post)

# 伞库：仅用于给上层一个单点链接目标，内部依赖方向由上面各 target 保证
add_library(xn_suite INTERFACE)
add_library(XN::suite ALIAS xn_suite)
target_link_libraries(xn_suite INTERFACE xn_io)

# ── XK 接入 ────────────────────────────────────────────────────────────────
# ⚠️ **默认 OFF**（D-45）：此前默认 ON，而 find_package 失败只 message(WARNING)
# ⇒ 构建「成功」但几何来源全无 ⇒ 全部几何入口静默返回 XN_NOT_IMPLEMENTED
# ⇒ 违反 AGENTS.md §3.3「覆盖披露上到门面」。**要接就必须接到；接不到就报错。**
if(XN_WITH_XK)
    find_package(XK CONFIG QUIET)
    if(XK_FOUND)
        # 网格能力（三角化 / BVH）在 xk_mesh，只链 xk_core 不够。
        target_link_libraries(xn_geomprep PUBLIC XK::xk_core XK::xk_mesh)
        # XN_HAVE_XK 是**公开降级契约宏**：公共头刻意不 #ifdef（见 lint-bless 登记），
        # 条件只约束实现。PUBLIC ⇒ 沿依赖链向下游各层传播（L4 适配器 → L6 策略族
        # → L9 仿真），无须在每个目标上重复声明。
        target_compile_definitions(xn_geomprep PUBLIC XN_HAVE_XK=1)
        message(STATUS "XN: 已接入几何内核 XK ${XK_VERSION}")
    else()
        message(FATAL_ERROR
            "XN: XN_WITH_XK=ON 但未找到几何内核 XK —— 拒绝静默降级（D-45）。\n"
            "     找不到 XK 时几何来源缺失，全部几何入口会返回 XN_NOT_IMPLEMENTED，\n"
            "     而构建却「成功」⇒ 覆盖披露失效（AGENTS.md §3.3）。\n"
            "     请用 -DCMAKE_PREFIX_PATH=<XK 安装前缀> 指定 XK，\n"
            "     或用 -DXN_WITH_XK=OFF 显式声明本次构建不接几何。")
    endif()
endif()

# ── 测试与基准 ──────────────────────────────────────────────────────────────
option(XN_BUILD_TESTS "构建测试可执行" ON)
option(XN_BUILD_BENCH "构建性能基准可执行（release 预设必需）" ON)

# ── Fuzz（诚实桩：选项为真，但目标未实现 ⇒ 开启即硬失败，不静默假绿）────────────
# ⚠️ **为什么需要这个 option**：`CMakePresets.json` 的 `fuzz` 预设设 `XN_ENABLE_FUZZ=ON`，
#   而本文件**从未声明过这个选项** ⇒ 它是个**死变量** ⇒ 配出来的「fuzz 构型」**其实就是一个
#   普通 ASan 构建**（名字叫 fuzz，不 fuzz）⇒ 与 AGENTS.md §3.4「诚实桩原则」、
#   台账 6520「门禁『不见了』比『门禁红了』更危险」同族 ⇒ **假绿比红更危险**。
#   ⇒ 处置：**声明为真选项**（默认 OFF ⇒ 不影响任何既有构型）＋ **ON 时配置期硬失败**，
#     把「尚未实现」写在配置期，而不是让人以为 fuzz 跑过了。
#   依据：`txt/XN/01_工程与代码规范.md` §1.2 的预设表把 `fuzz` 标为「⬜ 规划中」
#   （fuzz 面落点＝NC 方言解析器 ＋ 后处理模态状态机）⇒ 实现前不得宣称可用。
option(XN_ENABLE_FUZZ "构建 libFuzzer 模糊测试目标（**尚未实现** ⇒ 开启即硬失败）" OFF)
if(XN_ENABLE_FUZZ)
    message(FATAL_ERROR
        "XN: XN_ENABLE_FUZZ=ON —— **fuzz 目标尚未实现**（仓内无 libFuzzer harness）。\n"
        "     与其配出一个「名为 fuzz、实为普通 ASan 构建」的假绿构型，不如在此硬失败。\n"
        "     实现落点见 txt/XN/01_工程与代码规范.md §1.2（NC 方言解析器 ＋ 后处理模态状态机）；\n"
        "     在此之前请用 -DXN_ENABLE_FUZZ=OFF（默认），或改用 asan 预设。")
endif()

# ⚠️ **骨架期守卫**：`tests/` 与 `bench/` 在 M1 落地前没有 CMakeLists.txt，
# 此时 `add_subdirectory` 会让**首次配置直接失败**——对一个"契约已冻结、
# 实现未开工"的仓库来说，这是最糟糕的失败点：新人 clone 下来第一条命令就红，
# 还没看到任何代码就先踩坑。
# ⇒ 改为：目录缺失或其 CMakeLists.txt 不存在时**如实 SKIPPED**，
# 不静默（打印明确消息），也不假装构建成功。
# 目录与 CMakeLists.txt 一旦落地，本守卫自动失效，走正常路径。
if(XN_BUILD_TESTS)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt")
        enable_testing()
        add_subdirectory(tests)
    else()
        message(STATUS "XN: tests/ 尚无 CMakeLists.txt，跳过测试目标（骨架期）")
    endif()
endif()

if(XN_BUILD_BENCH)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/bench/CMakeLists.txt")
        add_subdirectory(bench)
    else()
        message(STATUS "XN: bench/ 尚无 CMakeLists.txt，跳过基准目标（G6 暂不可用）")
    endif()
endif()

# ── 端到端演示 ────────────────────────────────────────────────────────────────
# **与 bench 的分工**：bench 是**性能**量具（G6 门禁）；demo 是**可行性/正确性**
# 的活证据（13 篇 §7 的演示关卡落地物）⇒ demo **不进任何门禁**，但**必须能构建**
# （构建期失败会被所有构型发现 ⇒ 等于半个门禁）。
#
# ★ **订正（2026-10-23，负责人 D-243）：上面「demo 不进任何门禁」这句现已不成立。**
#   上段原句**原样保留作考古线索**。
#   · **旧决策的理由**是「demo 是**活证据**（人看它），不是**量具**（机器比它）」。
#   · **W240 / P3 改变了这个前提**：demo stdout 现在有了 ① **归一化规则 5 条**
#     （N1 CRLF→LF／N2 仓库根→`<ROOT>`／N3 构建目录→`<BUILD>`／N4 ISO 时间戳→`<TS>`／
#     N5 日期→`<DATE>`）② **冻结基线** `tools/gates/output-baseline.txt`
#     ③ **非确定性自检**（同一产物两遍哈希不同 ⇒ 判红，不静默跳过）⇒ ⇒
#     **demo 已经是可比的确定性产物** ⇒ ⇒ 它**成了量具** ⇒ ⇒ 允许注册为门禁
#     （`xn_gate_output_baseline`，见 `cmake/XNGates.cmake`）。
#   · **为什么值得接**：台账里「demo stdout 逐字节不变」这类断言出现 **118** 次，
#     且被 D-221 ② 当作**行为保持型优化的唯一硬证据**；而此前 `git grep` 只在台账
#     自身命中 ⇒ 代码／测试／工具**零命中** ⇒ 这条「证据」**没有任何机器检查**。
#   · ★ **由此确立的纪律**：demo 输出**故意变更**时，必须**在同一个提交里**重拍基线
#     ⇒ ⇒ 变更因此变成**显式的**；**不得**先改行为、事后补基线（那正是「静默腐烂」）。
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/demo/CMakeLists.txt")
    add_subdirectory(demo)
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
    contract_check          "GC  契约交叉校验：公共头 ↔ 文档的符号一致性（悬挂引用即红）"
    contract_check_selftest "GC  契约交叉校验的鉴别力护栏（判据自测 18 组正反例）"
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
    "GC contract_check:契约交叉校验——公共头 ↔ 文档的符号一致性"
    "GC contract_check_selftest:契约交叉校验的鉴别力护栏——判据自测 18 组正反例"
)

include(cmake/XNGates.cmake)

# ── 常驻守望进程（开发期）─────────────────────────────────────────────────
# 见 txt/XN/23_项目决策记录.md D-13：把"波末验收"前移为"落盘即验"。
# 它是**开发期工具**，不进门禁（门禁由 XNGates.cmake 注册，两者职责不同）。
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    add_custom_target(xn_watch
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/xn_watch.py
                --root ${CMAKE_CURRENT_SOURCE_DIR}
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        COMMENT "XN 常驻守望：变更后自动 configure/build/test/门禁（Ctrl-C 退出）")
    message(STATUS "XN: 常驻守望目标 xn_watch 已就绪（cmake --build build --target xn_watch）")
endif()