# ── XN 端到端演示目标（demo/xn_demo.cpp）────────────────────────────────────────
#
# **定位**：bench 是**性能**门禁（G6）的量具；demo 是**可行性/正确性**的活证据
# （13 篇 §7 的演示关卡落地物）。两者**不混**：demo 不测时间、不进任何门禁，
# 只在**有人想看"引擎到底跑不跑得通"**时给出可复现的一次运行输出。
#
# **纪律**：
#   ① demo 只用**公开入口**，不改引擎状态 ⇒ 它是**观察者**，不是测试。
#   ② demo 的自检**自带**（不依赖 tests/ 框架）⇒ 任何人 clone 下来就能跑。
#   ③ demo **不参与**任何门禁判定（不注册 ctest 项）⇒ 它坏了不判红，
#      但**必须**能跑（构建期失败会被所有构型发现）。

add_executable(xn_demo
    xn_demo.cpp
)

# 按 00 篇 §3 的层序链接（与 bench 同口径）。
target_link_libraries(xn_demo PRIVATE
    xn_core xn_math xn_tool xn_machine xn_geomprep
    xn_motion xn_setup xn_strategy xn_ik xn_sim xn_post xn_plan xn_io)

# 与 tests/ 同档的告警集：demo 是**交付给用户看**的东西 ⇒ 告警即缺陷。
if(MSVC)
    target_compile_options(xn_demo PRIVATE /W4 /WX /permissive- /Zc:__cplusplus)
else()
    target_compile_options(xn_demo PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# 构型与工具链身份：打进二进制，让 demo 的输出**自带**"我是谁编的"。
target_compile_definitions(xn_demo PRIVATE
    XN_DEMO_BUILD_TYPE="${CMAKE_BUILD_TYPE}"
    XN_DEMO_COMPILER="${CMAKE_CXX_COMPILER_ID}-${CMAKE_CXX_COMPILER_VERSION}")

message(STATUS "XN demo：端到端演示目标 xn_demo 已注册（构建产物在 bin/xn_demo）")
