#!/bin/bash
# =============================================================================
# XN CI 作业定义 —— 构建 + 单测 + 全部门禁，产出机器可读的逐项判定行
# =============================================================================
#
# 为什么有这份脚本：
#   本仓此前**没有任何 CI** ⇒ 门禁全靠人在本机手工跑 ⇒ 性能回归防护等于无防护
#   （任何一次提交都能悄悄把门禁基线拖坏，而没人会发现）。
#   本脚本把「构建 + xn_tests + ctest + 全部门禁」固化成**一条命令**，
#   在**任何 Linux 机器**上跑完并给出**机器可读的退出码**。
#
# 两种档位（--tier）：
#   generic —— 通用机档（默认）。构建 + 单测 + ctest + 静态门禁。
#              **任何 Linux 机可跑，必须全绿**。
#   perf    —— 专用机档。在通用机档之上**追加**性能门禁（G6）。
#              性能门禁只在**专用机**上才有意义（固定硬件、固定负载）⇒
#              **普通机上绝不硬跑**（否则会产出「假红」）⇒
#              非专用机时该项记为 SKIP 并说明原因。
#
# 纪律：
#   ① **构型自省**：门禁在 `cmake/XNGates.cmake` 里是**条件注册**的
#      （abi 看基线文件在不在、bench 看构型+基线+目标、output_baseline 看 demo 目标在不在）
#      ⇒ **门禁数量随构型变** ⇒ 本脚本**不硬编码门禁清单**，
#      而是先**枚举本次构型实际注册了哪些 ctest 项**，再逐项跑。
#   ② **判定行**：每一项都打印 `XXX_RC=` 判定行（本仓的判定纪律）。
#      `XXX_RC=` 的取值：
#        · 非负整数 —— 该项**真的跑了**，值是它的退出码；
#        · `SKIP`   —— 该项**没有跑**，且**这是预期的**（条件不满足 / 不在本档位）；
#        · `MISSING`—— 该项**没有跑**，且**这本身就是问题**（无条件注册的门禁没出现，
#                      或条件满足却没产出 ctest 项 ⇒ 「门禁不见了比门禁红了更危险」）。
#      配套 `XXX_STATUS=`：`PASS` / `FAIL` / `INDETERMINATE` / `SKIP`。
#   ③ **红 vs 无法判定**：性能门禁的退出码有语义分层
#      （0 绿 / 1 回退 / 2 用法错 / 3 不可判定 / 4 口径不符拒绝判定）
#      ⇒ 3 与 4 记为 `INDETERMINATE`：**既不当绿、也不当红**，
#      且总判定行会是 `CI_VERDICT=INDETERMINATE`（退出码 2）⇒ 不会假绿。
#   ④ **隔离**：**不占用仓库根的 `build/`**（别的组正在用）
#      ⇒ 默认构建目录在 `${TMPDIR:-/tmp}/xn_ci_*`；可用 `--build-dir` 改。
#   ⑤ **幂等**：重复跑结果一致（可重复配置、可重复构建、日志逐次覆盖不清空历史）。
#
# 用法：
#   tools/ci/xn_ci.sh                          # 通用机档（默认）
#   tools/ci/xn_ci.sh --tier perf              # 专用机档（性能项会被 SKIP）
#   tools/ci/xn_ci.sh --tier perf --perf-machine   # 专用机档（真跑性能门禁）
#   tools/ci/xn_ci.sh --help
#
# 退出码：
#   0 = CI_VERDICT=PASS
#   1 = CI_VERDICT=FAIL
#   2 = CI_VERDICT=INDETERMINATE（有一项无法判定——**不是绿**）
#   64 = 用法错误 / 前置条件不满足（脚本自己没能开工）
# =============================================================================

set -u

# ── 自身位置 → 仓库根（脚本随仓库走 ⇒ 默认源目录就是它上面两层的仓库根）──────
SCRIPT_PATH=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
DEFAULT_SRC=$(cd -- "${SCRIPT_PATH}/../.." && pwd)

# ── 门禁条件登记表（**不在本脚本里硬编码门禁清单**）──────────────────────────
EXPECT_FILE_REL="tools/gates/gatereg-expect.txt"
COND_FILE_REL="tools/gates/gateitems-expect.txt"

# 性能门禁的 ctest 项名（唯一一处硬编码——因为它有**专属的退出码语义**）
PERF_ITEM="xn_gate_bench"

# ── 默认值 ──────────────────────────────────────────────────────────────────
TIER="generic"
PERF_MACHINE=0
REQUIRE_PERF=0
SRC=""
BUILD_DIR=""
LOG_DIR=""
BUILD_TYPE=""
BUILD_TYPE_SET=0
JOBS=4
CLEAN=0

usage() {
    cat <<'EOF'
XN CI job: build + unit tests + all registered gates, machine-readable verdicts.

Usage: tools/ci/xn_ci.sh [options]

  --tier generic|perf     Job tier. generic = build+unit+ctest+static gates (default).
                          perf = generic PLUS the performance gate (G6).
  --perf-machine          Declare "this host IS a dedicated performance machine".
                          Only meaningful with --tier perf. Without it, the
                          performance item is SKIPped (never a false red).
  --require-perf          Fail the job if the performance item was not evaluated
                          (for dedicated-machine pipelines that must not silently skip).
  --source-dir DIR        Source tree to build/test (default: repo root of this script).
  --build-dir DIR         Isolated build dir (default: ${TMPDIR:-/tmp}/xn_ci_<tier>).
                          NEVER the repository's own build/ by default.
  --log-dir DIR           Where to keep logs (default: <build-dir>/ci-logs).
  --build-type NAME       CMAKE_BUILD_TYPE (default: Dev; Release for --tier perf
                          --perf-machine). Overridden explicitly -> honoured as-is.
  --jobs N                Parallelism for gate execution and ctest (default: 4).
  --clean                 Remove the build dir before configuring (idempotent re-run).
  -h, --help              This text.

Exit codes: 0 = PASS, 1 = FAIL, 2 = INDETERMINATE, 64 = usage/precondition error.
EOF
}

# ── 参数解析 ────────────────────────────────────────────────────────────────
while [ $# -gt 0 ]; do
    case "$1" in
        --tier)          [ $# -ge 2 ] || { echo "ERROR: --tier needs a value" >&2; exit 64; }; TIER="$2"; shift 2 ;;
        --tier=*)        TIER="${1#*=}"; shift ;;
        --perf-machine)  PERF_MACHINE=1; shift ;;
        --require-perf)  REQUIRE_PERF=1; shift ;;
        --source-dir)    [ $# -ge 2 ] || { echo "ERROR: --source-dir needs a value" >&2; exit 64; }; SRC="$2"; shift 2 ;;
        --source-dir=*)  SRC="${1#*=}"; shift ;;
        --build-dir)     [ $# -ge 2 ] || { echo "ERROR: --build-dir needs a value" >&2; exit 64; }; BUILD_DIR="$2"; shift 2 ;;
        --build-dir=*)   BUILD_DIR="${1#*=}"; shift ;;
        --log-dir)       [ $# -ge 2 ] || { echo "ERROR: --log-dir needs a value" >&2; exit 64; }; LOG_DIR="$2"; shift 2 ;;
        --log-dir=*)     LOG_DIR="${1#*=}"; shift ;;
        --build-type)    [ $# -ge 2 ] || { echo "ERROR: --build-type needs a value" >&2; exit 64; }; BUILD_TYPE="$2"; BUILD_TYPE_SET=1; shift 2 ;;
        --build-type=*)  BUILD_TYPE="${1#*=}"; BUILD_TYPE_SET=1; shift ;;
        --jobs)          [ $# -ge 2 ] || { echo "ERROR: --jobs needs a value" >&2; exit 64; }; JOBS="$2"; shift 2 ;;
        --jobs=*)        JOBS="${1#*=}"; shift ;;
        --clean)         CLEAN=1; shift ;;
        -h|--help)       usage; exit 0 ;;
        *)               echo "ERROR: unknown argument: $1" >&2; usage >&2; exit 64 ;;
    esac
done

case "$TIER" in
    generic|perf) ;;
    *) echo "ERROR: --tier must be 'generic' or 'perf' (got '$TIER')" >&2; exit 64 ;;
esac
case "$JOBS" in
    ''|*[!0-9]*) echo "ERROR: --jobs must be a positive integer (got '$JOBS')" >&2; exit 64 ;;
esac
[ "$JOBS" -ge 1 ] || { echo "ERROR: --jobs must be >= 1" >&2; exit 64; }

[ -n "$SRC" ] || SRC="$DEFAULT_SRC"
if [ ! -d "$SRC" ]; then
    echo "ERROR: source dir not found: $SRC" >&2
    exit 64
fi
SRC=$(cd -- "$SRC" && pwd)

# ── 构型（build type）解析 ──────────────────────────────────────────────────
#   generic 档 → Dev（默认）
#   perf 档 + --perf-machine → Release（性能门禁的注册条件之一就是 release）
#   perf 档 + 普通机 → 仍用 Dev（**不浪费一次 Release 构建去跑一个注定 SKIP 的项**）
if [ "$BUILD_TYPE_SET" -eq 1 ]; then
    :
elif [ "$TIER" = "perf" ] && [ "$PERF_MACHINE" -eq 1 ]; then
    BUILD_TYPE="Release"
else
    BUILD_TYPE="Dev"
fi
BUILD_TYPE_LOWER=$(printf '%s' "$BUILD_TYPE" | tr '[:upper:]' '[:lower:]')

# ── 构建目录 / 日志目录 ─────────────────────────────────────────────────────
[ -n "$BUILD_DIR" ] || BUILD_DIR="${XN_CI_BUILD_DIR:-${TMPDIR:-/tmp}/xn_ci_${TIER}}"
[ -n "$LOG_DIR" ] || LOG_DIR="${XN_CI_LOG_DIR:-${BUILD_DIR}/ci-logs}"

# ── 安全护栏：--clean 不许删危险路径 ─────────────────────────────────────────
case "$BUILD_DIR" in
    /|"$SRC") echo "ERROR: refusing to use build dir '$BUILD_DIR'" >&2; exit 64 ;;
esac
case "$SRC/" in
    "$BUILD_DIR"/*) echo "ERROR: source dir '$SRC' is inside build dir '$BUILD_DIR'" >&2; exit 64 ;;
esac

#   构建目录若已被**另一个源码树**配置过 ⇒ 复用它会得到**张冠李戴**的产物
#   ⇒ 直接拒绝（而不是让 CMake 在后面报一个更难懂的错）。
if [ -f "$BUILD_DIR/CMakeCache.txt" ]; then
    cached_src=$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$BUILD_DIR/CMakeCache.txt" | head -1)
    if [ -n "$cached_src" ] && [ "$cached_src" != "$SRC" ]; then
        echo "ERROR: build dir '$BUILD_DIR' was already configured for a different source tree" >&2
        echo "       cached source: $cached_src" >&2
        echo "       wanted source: $SRC" >&2
        echo "       => pick another --build-dir (or pass --clean) — refusing to reuse it" >&2
        exit 64
    fi
fi
if [ "$BUILD_DIR" = "$SRC/build" ]; then
    echo "WARNING: build dir is the repository's own build/ — other groups may be using it" >&2
fi

if [ "$CLEAN" -eq 1 ]; then
    rm -rf -- "$BUILD_DIR"
fi
mkdir -p -- "$LOG_DIR" || { echo "ERROR: cannot create log dir: $LOG_DIR" >&2; exit 64; }
RC_DIR="$LOG_DIR/rc"
mkdir -p -- "$RC_DIR" || { echo "ERROR: cannot create rc dir: $RC_DIR" >&2; exit 64; }

SUMMARY_LOG="$LOG_DIR/summary.log"
: > "$SUMMARY_LOG"

# ── 输出：机器判定行一律 ASCII（UPPER_KEY=VALUE），人读的话用 `# ` 前缀 ──────
say()  { printf '%s\n' "$*"; }
kv()   { printf '%s=%s\n' "$1" "$2"; printf '%s=%s\n' "$1" "$2" >> "$SUMMARY_LOG"; }
note() { printf '# %s\n' "$*"; printf '# %s\n' "$*" >> "$SUMMARY_LOG"; }

# ── 判定结果累积 ────────────────────────────────────────────────────────────
FAILED_ITEMS=""
INDET_ITEMS=""
SKIP_ITEMS=""
EVALUATED=0
TOTAL_ITEMS=0
PERF_STATUS="NOT_IN_TIER"
PERF_REASON=""
PERF_RC=""

# ── 工具：某目标在本次构型里是否存在 ────────────────────────────────────────
#   判据与 tools/gates/gateitems.py 同源：CMake 自己生成的
#   CMakeFiles/TargetDirectories.txt（**所有生成器都有**，configure 之后即有，
#   **含各子目录里的目标**——xn_demo 在 <build>/demo/CMakeFiles/xn_demo.dir、
#   xn_bench 在 <build>/bench/CMakeFiles/xn_bench.dir
#   ⇒ 只看 <build>/CMakeFiles/<名>.dir 会**误判为不存在**）。
target_exists() {
    local bdir="$1" name="$2" td
    td="$bdir/CMakeFiles/TargetDirectories.txt"
    if [ -f "$td" ]; then
        if grep -qE "/CMakeFiles/${name}\.dir$" "$td"; then
            return 0
        fi
        return 1
    fi
    [ -d "$bdir/CMakeFiles/${name}.dir" ]
}

# ── 工具：评估一组注册条件原子式 ────────────────────────────────────────────
#   原子式语法与 tools/gates/gateitems-expect.txt 一致：
#     baseline:<仓库相对路径> / build_type:<构型名> / target:<目标名>
#   输出：OK  或  FAIL:<原因 slug>:<细节 slug>
eval_atoms() {
    local atoms="$1" bdir="$2" bt="$3"
    local a val
    local IFS=','
    for a in $atoms; do
        a=$(printf '%s' "$a" | sed 's/^[[:space:]]*//; s/[[:space:]]*$//')
        case "$a" in
            baseline:*)
                val="${a#baseline:}"
                if [ ! -f "$SRC/$val" ]; then
                    printf 'FAIL:baseline_missing:%s' "$val"
                    return 0
                fi
                ;;
            build_type:*)
                val="${a#build_type:}"
                if [ "$bt" != "$val" ]; then
                    printf 'FAIL:build_type_mismatch:%s_vs_%s' "$bt" "$val"
                    return 0
                fi
                ;;
            target:*)
                val="${a#target:}"
                if ! target_exists "$bdir" "$val"; then
                    printf 'FAIL:target_missing:%s' "$val"
                    return 0
                fi
                ;;
            "")
                ;;
            *)
                printf 'FAIL:unknown_atom:%s' "$a"
                return 0
                ;;
        esac
    done
    printf 'OK'
}

# ── 工具：读登记表 ──────────────────────────────────────────────────────────
#   期望门禁清单（来自冻结清单 tools/gates/gatereg-expect.txt）
read_expected() {
    local f="$SRC/$EXPECT_FILE_REL"
    [ -f "$f" ] || return 1
    grep -E '^[[:space:]]*GATE[[:space:]]*\|' "$f" \
        | cut -d'|' -f2 \
        | sed 's/^[[:space:]]*//; s/[[:space:]]*$//' \
        | grep -v '^$'
}

#   条件登记表（tools/gates/gateitems-expect.txt）：输出 "testname<TAB>atoms"
read_conds() {
    local f="$SRC/$COND_FILE_REL" line t a
    [ -f "$f" ] || return 1
    while IFS= read -r line; do
        [ -n "$line" ] || continue
        t=$(printf '%s\n' "$line" | cut -d'|' -f2 | sed 's/^[[:space:]]*//; s/[[:space:]]*$//')
        a=$(printf '%s\n' "$line" | cut -d'|' -f3 | sed 's/^[[:space:]]*//; s/[[:space:]]*$//')
        [ -n "$t" ] || continue
        printf '%s\t%s\n' "$t" "$a"
    done < "$f"
}

cond_atoms_for() {
    local want="$1" line t a
    while IFS= read -r line; do
        [ -n "$line" ] || continue
        t=$(printf '%s\n' "$line" | cut -f1)
        a=$(printf '%s\n' "$line" | cut -f2)
        if [ "$t" = "$want" ]; then
            printf '%s' "$a"
            return 0
        fi
    done < "$COND_FILE"
    return 1
}

# =============================================================================
# 0. 前置检查
# =============================================================================
kv CI_TIER "$TIER"
kv CI_SOURCE_DIR "$SRC"
kv CI_BUILD_DIR "$BUILD_DIR"
kv CI_LOG_DIR "$LOG_DIR"
kv CI_BUILD_TYPE "$BUILD_TYPE"
kv CI_JOBS "$JOBS"

preflight_rc=0
for tool in cmake ninja python3 ctest; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        note "preflight: required tool not found: $tool"
        preflight_rc=1
    fi
done
if [ ! -f "$SRC/CMakeLists.txt" ]; then
    note "preflight: no CMakeLists.txt in source dir: $SRC"
    preflight_rc=1
fi
#   静态门禁**覆盖面核对**（tools/gates/coverage.py）靠 `git ls-files` 取 tracked 清单
#   ⇒ 源码树**必须是 git 工作树** ⇒ 这里先查一次并如实报出来（不是硬失败：
#   门禁自己会判红，脚本只负责把「环境缺什么」说清楚，别让人对着门禁日志猜）。
if git -C "$SRC" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    tracked_n=$(git -C "$SRC" ls-files 2>/dev/null | wc -l | tr -d ' ')
    kv CI_GIT_WORKTREE "yes"
    note "preflight: source tree is a git work tree ($tracked_n tracked files)"
else
    kv CI_GIT_WORKTREE "no"
    note "preflight: source tree is NOT a git work tree — the static-coverage gate enumerates tracked files via git and will report red"
fi
kv PREFLIGHT_RC "$preflight_rc"
if [ "$preflight_rc" -ne 0 ]; then
    kv CI_VERDICT "FAIL"
    kv CI_EXIT_CODE "64"
    exit 64
fi

# =============================================================================
# 1. 配置（configure）
# =============================================================================
cfg_log="$LOG_DIR/configure.log"
cmake -S "$SRC" -B "$BUILD_DIR" -G Ninja \
      -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
      -DXN_WITH_XK=OFF \
      -DXN_BUILD_TESTS=ON > "$cfg_log" 2>&1
cfg_rc=$?
kv CONFIGURE_RC "$cfg_rc"
if [ "$cfg_rc" -ne 0 ]; then
    note "configure failed — tail of $cfg_log:"
    tail -n 30 "$cfg_log" | sed 's/^/#   /'
    kv CI_FAILED_ITEMS "configure"
    kv CI_VERDICT "FAIL"
    kv CI_EXIT_CODE "1"
    exit 1
fi

# =============================================================================
# 2. 构型自省：本次构型**实际注册了哪些 ctest 门禁**
#    （不硬编码清单 —— 门禁是条件注册的，数量随构型变）
# =============================================================================
CTEST_FILE="$BUILD_DIR/CTestTestfile.cmake"
if [ ! -f "$CTEST_FILE" ]; then
    note "enumeration: $CTEST_FILE not found (configure did not generate it?)"
    kv ENUM_RC "1"
    kv CI_FAILED_ITEMS "enumerate"
    kv CI_VERDICT "FAIL"
    kv CI_EXIT_CODE "1"
    exit 1
fi

REGISTERED_FILE="$LOG_DIR/registered-gates.txt"
( cd "$BUILD_DIR" && ctest -N -L gate 2>/dev/null ) \
    | sed -n 's/^[[:space:]]*Test[[:space:]]*#[0-9]\+:[[:space:]]*//p' \
    | grep -v '^$' | sort > "$REGISTERED_FILE"
enum_rc=0
kv ENUM_RC "$enum_rc"
note "registered ctest gate items in this configuration: $(wc -l < "$REGISTERED_FILE" | tr -d ' ')"

gate_is_registered() {
    grep -qxF "$1" "$REGISTERED_FILE"
}

#   期望清单（冻结清单）+ 条件登记表
EXPECT_FILE="$LOG_DIR/expected-gates.txt"
COND_FILE="$LOG_DIR/cond-gates.tsv"
: > "$EXPECT_FILE"
: > "$COND_FILE"
if read_expected > "$EXPECT_FILE"; then
    note "expected gate list read from $EXPECT_FILE_REL"
else
    note "WARNING: $EXPECT_FILE_REL not found — cannot detect 'a gate vanished' (only registered items will be run)"
fi
if read_conds > "$COND_FILE"; then
    COND_TABLE_PRESENT=1
    note "conditional registration table read from $COND_FILE_REL"
else
    COND_TABLE_PRESENT=0
    note "WARNING: $COND_FILE_REL not found — cannot distinguish 'condition not met' from 'a gate vanished' (unregistered expected gates are reported as SKIP, not FAIL)"
fi
#   期望清单读不出来 ⇒ **一项门禁都不会被执行** ⇒ 这样的作业**绝不能报绿**
if [ ! -s "$EXPECT_FILE" ]; then
    note "expected gate list is empty or unreadable ($EXPECT_FILE_REL) — nothing would be enforced => FAIL (a job that enforces nothing must not report green)"
    kv ENUM_RC "1"
    kv CI_FAILED_ITEMS "expected_gate_list_empty"
    kv CI_VERDICT "FAIL"
    kv CI_EXIT_CODE "1"
    exit 1
fi

# =============================================================================
# 3. 构建
# =============================================================================
build_log="$LOG_DIR/build.log"
cmake --build "$BUILD_DIR" -j "$JOBS" > "$build_log" 2>&1
build_rc=$?
kv BUILD_RC "$build_rc"
if [ "$build_rc" -ne 0 ]; then
    note "build failed — tail of $build_log:"
    tail -n 30 "$build_log" | sed 's/^/#   /'
fi

# =============================================================================
# 4. 单测二进制（直接跑一次 —— ctest 之外再确认一次产物本身）
# =============================================================================
TESTS_BIN="$BUILD_DIR/bin/xn_tests"
if [ -x "$TESTS_BIN" ]; then
    "$TESTS_BIN" > "$LOG_DIR/xn_tests.log" 2>&1
    tests_rc=$?
else
    tests_rc=127
    note "unit test binary not found: $TESTS_BIN"
fi
kv XN_TESTS_RC "$tests_rc"
if [ "$tests_rc" -ne 0 ]; then
    tail -n 20 "$LOG_DIR/xn_tests.log" 2>/dev/null | sed 's/^/#   /'
fi

# =============================================================================
# 5. 逐项跑门禁（每项单独一次 ctest 调用 ⇒ 拿到**该项**自己的退出码）
# =============================================================================
_run_one_gate() {
    local tname="$1"
    local logf="$LOG_DIR/gate_${tname}.log"
    local rc
    ( cd "$BUILD_DIR" && ctest -R "^${tname}\$" --output-on-failure ) > "$logf" 2>&1
    rc=$?
    printf '%s\n' "$rc" > "$RC_DIR/${tname}.rc"
    return 0
}

_run_gates() {
    local maxp="$1"
    shift
    local nm running=0
    for nm in "$@"; do
        _run_one_gate "$nm" &
        running=$((running + 1))
        if [ "$running" -ge "$maxp" ]; then
            wait -n 2>/dev/null || true
            running=$((running - 1))
        fi
    done
    wait
}

#   收集要跑的门禁项（按期望清单的顺序 ⇒ 输出稳定）
RUN_LIST=""
SKIP_LIST=""
while IFS= read -r gname; do
    [ -n "$gname" ] || continue
    TOTAL_ITEMS=$((TOTAL_ITEMS + 1))
    short="${gname#xn_gate_}"

    # —— 性能门禁：永远**不由 ctest 路径执行**（理由见文件头纪律 ③）——
    if [ "$gname" = "$PERF_ITEM" ]; then
        continue
    fi

    if gate_is_registered "$gname"; then
        RUN_LIST="$RUN_LIST $gname"
    else
        atoms=$(cond_atoms_for "$gname" 2>/dev/null || true)
        if [ -z "$atoms" ] && [ "$COND_TABLE_PRESENT" -eq 1 ]; then
            # 无条件注册的门禁却没出现 ⇒ 「门禁不见了比门禁红了更危险」⇒ 判红
            kv "GATE_${short}_RC" "MISSING"
            kv "GATE_${short}_STATUS" "FAIL"
            kv "GATE_${short}_REASON" "unconditional_gate_absent"
            note "gate $gname is registered unconditionally but produced NO ctest item => FAIL (a vanished gate is worse than a red gate)"
            FAILED_ITEMS="$FAILED_ITEMS $gname"
        elif [ -z "$atoms" ]; then
            # **没有条件登记表** ⇒ 分不清「条件不满足」与「门禁不见了」
            # ⇒ 降级为告警（不判红 —— 宁可少报，不报假红）。
            #    （源码级的「门禁块被删」仍由仓内 xn_gate_gatereg 独立兜住。）
            kv "GATE_${short}_RC" "SKIP"
            kv "GATE_${short}_STATUS" "SKIP"
            kv "GATE_${short}_REASON" "condition_table_missing"
            note "gate $gname is not registered and $COND_FILE_REL is absent => reported as SKIP (cannot tell 'condition not met' from 'gate vanished')"
            SKIP_LIST="$SKIP_LIST $gname"
        else
            verdict=$(eval_atoms "$atoms" "$BUILD_DIR" "$BUILD_TYPE_LOWER")
            if [ "$verdict" = "OK" ]; then
                kv "GATE_${short}_RC" "MISSING"
                kv "GATE_${short}_STATUS" "FAIL"
                kv "GATE_${short}_REASON" "condition_met_but_item_absent"
                note "gate $gname: its registration condition holds but NO ctest item was produced => FAIL"
                FAILED_ITEMS="$FAILED_ITEMS $gname"
            else
                reason_slug=$(printf '%s' "$verdict" | cut -d: -f2)
                detail_slug=$(printf '%s' "$verdict" | cut -d: -f3)
                kv "GATE_${short}_RC" "SKIP"
                kv "GATE_${short}_STATUS" "SKIP"
                kv "GATE_${short}_REASON" "$reason_slug"
                kv "GATE_${short}_DETAIL" "$detail_slug"
                note "gate $gname: not registered in this configuration ($reason_slug / $detail_slug) => SKIP (design behaviour, not a failure)"
                SKIP_LIST="$SKIP_LIST $gname"
            fi
        fi
    fi
done < "$EXPECT_FILE"

#   期望清单之外却真的注册了的门禁 ⇒ 只告警（不判红，避免误伤）
while IFS= read -r gname; do
    [ -n "$gname" ] || continue
    if ! grep -qxF "$gname" "$EXPECT_FILE"; then
        note "WARNING: ctest item $gname is registered but is NOT in $EXPECT_FILE_REL => not enforced by this job"
    fi
done < "$REGISTERED_FILE"

#   跑（并行，单项独立 ⇒ 互不掩盖）
# shellcheck disable=SC2086
_run_gates "$JOBS" $RUN_LIST

#   汇总门禁结果
for gname in $RUN_LIST; do
    short="${gname#xn_gate_}"
    rcfile="$RC_DIR/${gname}.rc"
    if [ -f "$rcfile" ]; then
        grc=$(cat "$rcfile")
    else
        grc=99
    fi
    EVALUATED=$((EVALUATED + 1))
    kv "GATE_${short}_RC" "$grc"
    if [ "$grc" -eq 0 ] 2>/dev/null; then
        kv "GATE_${short}_STATUS" "PASS"
    else
        kv "GATE_${short}_STATUS" "FAIL"
        FAILED_ITEMS="$FAILED_ITEMS $gname"
        note "gate $gname FAILED (rc=$grc) — see $LOG_DIR/gate_${gname}.log"
        tail -n 25 "$LOG_DIR/gate_${gname}.log" 2>/dev/null | sed 's/^/#   /'
    fi
done

# =============================================================================
# 6. 性能门禁（仅 perf 档；仅专用机）
#    退出码语义（tools/benchgate.py）：
#      0 = 通过 / 1 = 回退判红 / 2 = 用法或参数错
#      3 = 不可判定（采样不足/缺 CPU 数据）——**不是判绿**
#      4 = 口径不符拒绝判定——**不是判绿**
#    ⇒ 3 与 4 一律记 INDETERMINATE（既不当绿、也不当红）
# =============================================================================
perf_short="${PERF_ITEM#xn_gate_}"
if [ "$TIER" = "perf" ]; then
    if [ "$PERF_MACHINE" -eq 0 ]; then
        PERF_STATUS="SKIP"
        PERF_REASON="not_perf_machine"
        kv "GATE_${perf_short}_RC" "SKIP"
        kv "GATE_${perf_short}_STATUS" "SKIP"
        kv "GATE_${perf_short}_REASON" "not_perf_machine"
        note "performance gate NOT evaluated: this host was not declared a dedicated performance machine (--perf-machine not given) => SKIP (a false red on an ordinary machine is worse than no measurement)"
        SKIP_LIST="$SKIP_LIST $PERF_ITEM"
    else
        # 专用机：真跑。命令**从构建产物里取**（CTestTestfile.cmake）⇒ 不硬编码路径。
        perf_line=$(grep -F "add_test([=[${PERF_ITEM}]=]" "$CTEST_FILE" | head -1)
        if [ -z "$perf_line" ]; then
            PERF_STATUS="SKIP"
            PERF_REASON="not_registered_in_this_configuration"
            kv "GATE_${perf_short}_RC" "SKIP"
            kv "GATE_${perf_short}_STATUS" "SKIP"
            kv "GATE_${perf_short}_REASON" "not_registered_in_this_configuration"
            note "performance gate NOT evaluated: $PERF_ITEM is not registered in this configuration (build type=$BUILD_TYPE) => SKIP"
            SKIP_LIST="$SKIP_LIST $PERF_ITEM"
        else
            perf_py=$(printf '%s\n' "$perf_line" | sed -n "s/^add_test(\[=\[${PERF_ITEM}\]=\] \"\([^\"]*\)\".*/\1/p")
            perf_tool=$(printf '%s\n' "$perf_line" | sed -n "s/^add_test(\[=\[${PERF_ITEM}\]=\] \"[^\"]*\" \"\([^\"]*\)\".*/\1/p")
            perf_base=$(printf '%s\n' "$perf_line" | sed -n 's/.*"--baseline" "\([^"]*\)".*/\1/p')
            perf_bench=$(printf '%s\n' "$perf_line" | sed -n 's/.*"--bench" "\([^"]*\)".*/\1/p')
            if [ -z "$perf_tool" ] || [ -z "$perf_base" ] || [ -z "$perf_bench" ]; then
                PERF_STATUS="SKIP"
                PERF_REASON="cannot_parse_registration"
                kv "GATE_${perf_short}_RC" "SKIP"
                kv "GATE_${perf_short}_STATUS" "SKIP"
                kv "GATE_${perf_short}_REASON" "cannot_parse_registration"
                note "performance gate NOT evaluated: cannot parse $PERF_ITEM's registration line out of CTestTestfile.cmake => SKIP"
                SKIP_LIST="$SKIP_LIST $PERF_ITEM"
            else
                perf_log="$LOG_DIR/gate_${PERF_ITEM}.log"
                "$perf_py" "$perf_tool" --baseline "$perf_base" --bench "$perf_bench" > "$perf_log" 2>&1
                perf_rc=$?
                PERF_RC="$perf_rc"
                EVALUATED=$((EVALUATED + 1))
                kv "GATE_${perf_short}_RC" "$perf_rc"
                case "$perf_rc" in
                    0)
                        PERF_STATUS="PASS"
                        kv "GATE_${perf_short}_STATUS" "PASS"
                        ;;
                    1)
                        PERF_STATUS="FAIL"
                        kv "GATE_${perf_short}_STATUS" "FAIL"
                        kv "GATE_${perf_short}_REASON" "performance_regression"
                        FAILED_ITEMS="$FAILED_ITEMS $PERF_ITEM"
                        note "performance gate FAILED: performance regression (rc=1) — see $perf_log"
                        tail -n 30 "$perf_log" 2>/dev/null | sed 's/^/#   /'
                        ;;
                    2)
                        PERF_STATUS="FAIL"
                        kv "GATE_${perf_short}_STATUS" "FAIL"
                        kv "GATE_${perf_short}_REASON" "usage_or_parameter_error"
                        FAILED_ITEMS="$FAILED_ITEMS $PERF_ITEM"
                        note "performance gate FAILED: usage/parameter error (rc=2) — see $perf_log"
                        ;;
                    3)
                        PERF_STATUS="INDETERMINATE"
                        kv "GATE_${perf_short}_STATUS" "INDETERMINATE"
                        kv "GATE_${perf_short}_REASON" "indeterminate_insufficient_samples"
                        INDET_ITEMS="$INDET_ITEMS $PERF_ITEM"
                        note "performance gate INDETERMINATE (rc=3): insufficient samples / missing CPU data — NOT green, NOT red"
                        tail -n 15 "$perf_log" 2>/dev/null | sed 's/^/#   /'
                        ;;
                    4)
                        PERF_STATUS="INDETERMINATE"
                        kv "GATE_${perf_short}_STATUS" "INDETERMINATE"
                        kv "GATE_${perf_short}_REASON" "indeterminate_protocol_mismatch"
                        INDET_ITEMS="$INDET_ITEMS $PERF_ITEM"
                        note "performance gate INDETERMINATE (rc=4): protocol mismatch, the tool refuses to judge — NOT green, NOT red"
                        tail -n 15 "$perf_log" 2>/dev/null | sed 's/^/#   /'
                        ;;
                    *)
                        PERF_STATUS="FAIL"
                        kv "GATE_${perf_short}_STATUS" "FAIL"
                        kv "GATE_${perf_short}_REASON" "unexpected_exit_code"
                        FAILED_ITEMS="$FAILED_ITEMS $PERF_ITEM"
                        note "performance gate FAILED: unexpected exit code $perf_rc — see $perf_log"
                        ;;
                esac
            fi
        fi
    fi
else
    # 通用机档：性能门禁**不评估**（即便本次构型恰好注册了它，也不跑 ⇒ 不产出假红）
    if gate_is_registered "$PERF_ITEM"; then
        kv "GATE_${perf_short}_RC" "SKIP"
        kv "GATE_${perf_short}_STATUS" "SKIP"
        kv "GATE_${perf_short}_REASON" "tier_generic_excludes_perf"
        note "performance gate is registered in this configuration but the generic tier does NOT evaluate it (it needs a dedicated machine) => SKIP"
    else
        atoms=$(cond_atoms_for "$PERF_ITEM" 2>/dev/null || true)
        if [ -n "$atoms" ]; then
            verdict=$(eval_atoms "$atoms" "$BUILD_DIR" "$BUILD_TYPE_LOWER")
            reason_slug=$(printf '%s' "$verdict" | cut -d: -f2)
            detail_slug=$(printf '%s' "$verdict" | cut -d: -f3)
        else
            reason_slug="condition_table_missing"
            detail_slug="no_conditional_registration_table"
        fi
        kv "GATE_${perf_short}_RC" "SKIP"
        kv "GATE_${perf_short}_STATUS" "SKIP"
        kv "GATE_${perf_short}_REASON" "$reason_slug"
        kv "GATE_${perf_short}_DETAIL" "$detail_slug"
        note "performance gate is not registered in this configuration ($reason_slug / $detail_slug) => SKIP (design behaviour)"
    fi
    SKIP_LIST="$SKIP_LIST $PERF_ITEM"
    PERF_STATUS="SKIP"
    PERF_REASON="tier_generic"
fi

# =============================================================================
# 7. 单元测试项（ctest 标签 unit）
# =============================================================================
UNIT_FILE="$LOG_DIR/registered-unit.txt"
( cd "$BUILD_DIR" && ctest -N -L unit 2>/dev/null ) \
    | sed -n 's/^[[:space:]]*Test[[:space:]]*#[0-9]\+:[[:space:]]*//p' \
    | grep -v '^$' | sort > "$UNIT_FILE"
UNIT_LIST=""
while IFS= read -r uname; do
    [ -n "$uname" ] || continue
    UNIT_LIST="$UNIT_LIST $uname"
done < "$UNIT_FILE"
if [ -n "$UNIT_LIST" ]; then
    # shellcheck disable=SC2086
    _run_gates "$JOBS" $UNIT_LIST
    for uname in $UNIT_LIST; do
        rcfile="$RC_DIR/${uname}.rc"
        if [ -f "$rcfile" ]; then
            urc=$(cat "$rcfile")
        else
            urc=99
        fi
        EVALUATED=$((EVALUATED + 1))
        kv "UNIT_${uname}_RC" "$urc"
        if [ "$urc" -eq 0 ] 2>/dev/null; then
            kv "UNIT_${uname}_STATUS" "PASS"
        else
            kv "UNIT_${uname}_STATUS" "FAIL"
            FAILED_ITEMS="$FAILED_ITEMS $uname"
            note "unit test item $uname FAILED (rc=$urc) — see $LOG_DIR/gate_${uname}.log"
            tail -n 25 "$LOG_DIR/gate_${uname}.log" 2>/dev/null | sed 's/^/#   /'
        fi
    done
fi

# =============================================================================
# 8. 整体 ctest 一把跑（覆盖本次构型的**全部** ctest 项）
#    ⚠️ 性能门禁**从这一步里排除**：它已由第 6 步**单独**评估过
#       （为了拿到**它自己的**退出码语义）⇒ 再跑一遍是白跑一遍昂贵基准。
# =============================================================================
CTEST_EXCLUDED=""
if [ "$TIER" = "perf" ] && [ "$PERF_MACHINE" -eq 1 ]; then
    CTEST_EXCLUDED="$PERF_ITEM"
elif gate_is_registered "$PERF_ITEM"; then
    CTEST_EXCLUDED="$PERF_ITEM"
fi
if [ -n "$CTEST_EXCLUDED" ]; then
    kv CI_CTEST_EXCLUDED "$CTEST_EXCLUDED"
    kv CI_CTEST_EXCLUDE_REASON "evaluated_separately_to_get_its_own_exit_code"
    ( cd "$BUILD_DIR" && ctest --output-on-failure -j "$JOBS" -E "^${CTEST_EXCLUDED}\$" ) \
        > "$LOG_DIR/ctest.log" 2>&1
else
    ( cd "$BUILD_DIR" && ctest --output-on-failure -j "$JOBS" ) > "$LOG_DIR/ctest.log" 2>&1
fi
ctest_rc=$?
kv CTEST_RC "$ctest_rc"
if [ "$ctest_rc" -ne 0 ]; then
    note "aggregate ctest FAILED (rc=$ctest_rc) — tail of $LOG_DIR/ctest.log:"
    grep -E '^\s*[0-9]+ - |tests passed|tests failed|Errors while' "$LOG_DIR/ctest.log" 2>/dev/null | sed 's/^/#   /' | tail -n 20
    if [ -z "$FAILED_ITEMS" ]; then
        FAILED_ITEMS="aggregate_ctest"
    fi
fi

# =============================================================================
# 9. 汇总判定
# =============================================================================
#   --require-perf：专用机流水线必须**真的**评估了性能门禁，否则判红
if [ "$REQUIRE_PERF" -eq 1 ] && [ "$PERF_STATUS" != "PASS" ] && [ "$PERF_STATUS" != "FAIL" ]; then
    FAILED_ITEMS="$FAILED_ITEMS performance_gate_not_evaluated"
    note "--require-perf: the performance gate was NOT evaluated (status=$PERF_STATUS) => job marked FAIL on purpose"
fi

kv CI_PERF_STATUS "$PERF_STATUS"
kv CI_PERF_RC "$PERF_RC"
kv CI_PERF_REASON "$PERF_REASON"
kv CI_TOTAL_ITEMS "$TOTAL_ITEMS"
kv CI_EVALUATED_ITEMS "$EVALUATED"
kv CI_FAILED_ITEMS "$(printf '%s' "$FAILED_ITEMS" | sed 's/^ *//; s/ *$//' | tr ' ' ',')"
kv CI_INDETERMINATE_ITEMS "$(printf '%s' "$INDET_ITEMS" | sed 's/^ *//; s/ *$//' | tr ' ' ',')"
kv CI_SKIPPED_ITEMS "$(printf '%s' "$SKIP_LIST" | sed 's/^ *//; s/ *$//' | tr ' ' ',')"

if [ -n "$FAILED_ITEMS" ]; then
    VERDICT="FAIL"
    EXIT_CODE=1
elif [ -n "$INDET_ITEMS" ]; then
    VERDICT="INDETERMINATE"
    EXIT_CODE=2
else
    VERDICT="PASS"
    EXIT_CODE=0
fi
kv CI_VERDICT "$VERDICT"
kv CI_EXIT_CODE "$EXIT_CODE"

note "logs kept in: $LOG_DIR"
note "summary    : $SUMMARY_LOG"

exit "$EXIT_CODE"
