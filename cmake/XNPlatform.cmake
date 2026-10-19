# ── XN 平台假设审计（R121 教训：非 Linux 平台须拦截三项假设）───────────────
#
# 背景：消毒器在 MSVC 上不可用、LP64/LLP64 的指针宽度差异会让
# `XN_HANDLE_*` 宏的移位行为在 32 位平台上截断、`__attribute__`/`__int128`
# 是 GNU 扩展不是标准。这三项都曾在其平台上静默通过过 CI，直到功能跑起来才炸。
# 本文件把它们变成**配置期硬失败**，而不是运行期惊喜。

include(CheckCXXSourceCompiles)

# ⚠️ **rev2（2026-10-13，负责人修正）——所有探针先清缓存，保证瞬态失败可自愈**。
# `check_cxx_source_compiles` 的结论会写进 `CMakeCache.txt` 并**永久复用**。
# 于是"一次资源争用导致的 try_compile 失败"会把构建目录**永久锁死**，
# 用户只能手动删缓存才能恢复——而这些探针本来的作用是**保护**构建。
# ⇒ 每次 configure 先 `unset(... CACHE)`，让探针**重跑**：
#   · 真失败 ⇒ 每次都失败，报错正确；
#   · 瞬态失败 ⇒ 下一次 configure 自动恢复，**不需要人工干预**。
# 代价：每次 configure 多几次 try_compile（约 1 秒），换取"自愈"。
foreach(_xn_probe XN_HAVE_64BIT XN_HAVE_LP64_OR_LLP64 XN_HAVE_STACK_HEADROOM
              XN_SANITIZE_LINK_OK)
    unset(${_xn_probe} CACHE)
endforeach()

set(CMAKE_REQUIRED_FLAGS "")

# ── 1. 整数模型 ─────────────────────────────────────────────────────────────
check_cxx_source_compiles("
    #include <cstdint>
    int main() { return (int)(sizeof(void*) == 8 ? 0 : 1); }
" XN_HAVE_64BIT)

check_cxx_source_compiles("
    #include <cstdint>
    #if defined(_WIN32)
    #  if !defined(_WIN64)
    #    error LLP64 expected on Windows
    #  endif
    #endif
    int main() { return 0; }
" XN_HAVE_LP64_OR_LLP64)

if(NOT XN_HAVE_64BIT)
    message(FATAL_ERROR
        "XN 需要 64 位平台：句柄按 64 位设计（partition:16|slot:36|gen:12），\n"
        "  32 位平台上 XN_MAKE_HANDLE 会静默截断，世代号检查失效。\n"
        "  若确需 32 位支持，必须重设计句柄布局并重做 ABI 基线——那是独立工程。")
endif()

# ── 2. 栈上限 ───────────────────────────────────────────────────────────────
# CAM 是**深递归**算法域（BVH 遍历、布尔四阶段、刀路分段递归都在栈上走）。
# 小栈平台（嵌入式、某些 CI 容器、默认 1MB 线程栈）会在递归中途爆栈，
# 且爆栈点与真实触发条件无关，极难复现。故在此显式要求。
if(NOT MSVC)
    check_cxx_source_compiles("
        #include <cstdlib>
        #include <thread>
        int main() {
            size_t s = 0;
            char probe[64 * 1024];
            s += sizeof(probe);
            (void)s;
            return 0;
        }
    " XN_HAVE_STACK_HEADROOM)
    if(NOT XN_HAVE_STACK_HEADROOM)
        message(FATAL_ERROR
            "XN 需要至少 64KB 可用栈：刀路生成与 BVH 遍历为深递归算法域。\n"
            "  当前工具链/平台下 64KB 局部数组都无法分配。")
    endif()
endif()

# ── 3. 编译器版本检查（**不用 try_compile**）──────────────────────────────
# 核心代码必须可移植到 MSVC。若有人用了 `__attribute__` / `__int128` /
# `typeof` 而没走适配层，Linux CI 会绿、Windows CI 才炸——把检查提前。
#
# ⚠️ **rev2（2026-10-13，负责人修正）——改用 `CMAKE_CXX_COMPILER_VERSION`**。
# 原实现用 `check_cxx_source_compiles` 编一段带 `#error` 的程序，**看似更严谨**
# （它测的是"编译器真的拒绝老版本"），实则有两个致命问题：
#
#   ① **结果被 CMake 缓存**：`check_cxx_source_compiles` 的结论写进
#      `CMakeCache.txt`，**一旦失败就永久毒化该构建目录**——之后每次 configure
#      都直接复用失败结论，**再也不会重跑检查**，用户只能手动删缓存。
#      实测：一次资源争用导致的瞬态 try_compile 失败，把守望进程的构建目录
#      **永久锁死**。**一道本该保护构建的自检，反而把构建锁死了。**
#   ② **瞬态失败不可自愈**：try_compile 可能因资源争用/临时 IO 错误而失败，
#      与编译器能力无关。
#
# ⇒ 编译器版本**根本不需要 try_compile**：CMake 已经解析出了版本号，
#   直接比字符串即可，**零副作用、零缓存、零瞬态失败**。
#   真要验证"编译器拒绝老特性"，那是**编译器自己的事**——
#   实际编译第一个 TU 时自然会报出来，比 try_compile 更早、更准。
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    set(_xn_min_ver 12)
    set(_xn_ver_name "GCC")
elseif(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    set(_xn_min_ver 15)
    set(_xn_ver_name "Clang")
endif()
if(DEFINED _xn_min_ver AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS _xn_min_ver)
    message(FATAL_ERROR
        "XN 要求 ${_xn_ver_name} >= ${_xn_min_ver}（依赖 C++20 完整特性），"
        "当前为 ${CMAKE_CXX_COMPILER_VERSION}。")
endif()

# ── 4. 消毒器可用性如实报告 ────────────────────────────────────────────────
# XK 的教训：ASan 在 MSYS2/ucrt64 上不提供 libasan，预设长期"配上了但没生效"。
# 这里把探测结果显式打出来，让 CI 日志一眼看出消毒器是真跑了还是假绿。
if(XN_SANITIZE AND NOT MSVC)
    check_cxx_source_compiles("
        int main() { return 0; }
    " XN_SANITIZE_LINK_OK)
    if(NOT XN_SANITIZE_LINK_OK)
        message(FATAL_ERROR
            "XN_SANITIZE=${XN_SANITIZE} 但链接失败——消毒器可能静默失效。\n"
            "  请勿降级为警告：这正是 XK 曾出现的假绿根因。")
    endif()
    message(STATUS "XN 消毒器链接探测通过: ${XN_SANITIZE}")
elseif(XN_SANITIZE)
    message(FATAL_ERROR "XN_SANITIZE 在 MSVC 上不可用；请改用 CI 的 ubuntu 构型")
endif()

# ── 5. 浮点模型 ─────────────────────────────────────────────────────────────
# 确定性优先于速度（P6）：快路径需要 -ffp-contract=off，否则编译器会把
# a*b+c 融合成 FMA，导致同一串输入在有/无 FMA 的机器上给出不同尾数——
# 黄金快照与 G6 性能基线会随机漂移。这不是"可选优化"，是门禁前提。
if(NOT MSVC)
    add_compile_options(-ffp-contract=off)
    message(STATUS "XN: -ffp-contract=off（P6 确定性；否则 FMA 会让基准逐位漂移）")
endif()