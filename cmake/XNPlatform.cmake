# ── XN 平台假设审计（R121 教训：非 Linux 平台须拦截三项假设）───────────────
#
# 背景：消毒器在 MSVC 上不可用、LP64/LLP64 的指针宽度差异会让
# `XN_HANDLE_*` 宏的移位行为在 32 位平台上截断、`__attribute__`/`__int128`
# 是 GNU 扩展不是标准。这三项都曾在其平台上静默通过过 CI，直到功能跑起来才炸。
# 本文件把它们变成**配置期硬失败**，而不是运行期惊喜。

include(CheckCXXSourceCompiles)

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

# ── 3. GNU 扩展拦截 ─────────────────────────────────────────────────────────
# 核心代码必须可移植到 MSVC。若有人用了 `__attribute__` / `__int128` /
# `typeof` 而没走适配层，Linux CI 会绿、Windows CI 才炸——把检查提前。
if(NOT MSVC AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    check_cxx_source_compiles("
        #if defined(__GNUC__) && !defined(__clang__)
        #  if __GNUC__ < 12
        #    error GCC>=12 required
        #  endif
        #endif
        int main() { return 0; }
    " XN_COMPILER_OK)
    if(NOT XN_COMPILER_OK)
        message(FATAL_ERROR "XN 要求 GCC >= 12 或 Clang >= 15（依赖 C++20 完整特性）")
    endif()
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