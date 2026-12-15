#!/usr/bin/env bash
# Lints the C++ of cpp/, as the CI does (rules/coding-rules/cpp.md):
# - clang-format, on every C++ file of cpp/ that git tracks (CPP-1);
# - clang-tidy, on every C++ file of cpp/ built by the presets linux and stm32f405, with the
#   compile database of each (CPP-2, CPP-3). esp32c3 is left out: clang does not know some of the
#   flags of the compiler of ESP-IDF.
# The configurations are cpp/.clang-format and cpp/.clang-tidy, those of ACT-Cpp-Packages.
#
# clang-tidy runs through a cache, scripts/clang_tidy_cache.py, which says what makes two runs the
# same: a file clean before, with the same includes, configuration and command, is not run again.
# The cache is cpp/build/clang-tidy-cache/; after a run that passes, it holds only the entries that
# run used or made. --fix runs without it.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/lint-cpp.sh          report the issues, exit non-zero if there is one
#   scripts/lint-cpp.sh --fix    also reformat the files, and apply the fixes clang-tidy can make
set -euo pipefail

cd "$(dirname "$0")/.."

fix=false
if [[ ${1:-} == --fix ]]; then
    fix=true
fi

status=0
step() { printf '\n=== %s\n' "$*"; }

# Runs a command without its standard output, which is shown only when the command fails: ninja
# writes there the errors of what it runs.
quiet() {
    local output code=0
    output=$("$@") || code=$?
    if ((code != 0)); then
        printf '%s\nlint-cpp.sh: exit %s: %s\n' "$output" "$code" "$*" >&2
    fi
    return "$code"
}

# A failure of git stops the script: an empty list would let clang-format pass on nothing.
list=$(git ls-files -- 'cpp/*.cpp' 'cpp/*.hpp' 'cpp/*.h' 'cpp/*.c')
if [[ -z $list ]]; then
    echo "lint-cpp.sh: git lists no C++ file in cpp/" >&2
    exit 1
fi
mapfile -t files <<< "$list"

step "clang-format"
if $fix; then
    clang-format-21 -i "${files[@]}"
else
    clang-format-21 --dry-run --Werror "${files[@]}" || status=1
fi

step "clang-tidy configuration"
(cd cpp && clang-tidy-21 --verify-config) || status=1

cache="$PWD/cpp/build/clang-tidy-cache"
if $fix; then
    tidy_args=(-fix -format)
else
    mkdir -p "$cache"
    # The calls of this run, and its start: an entry not used since is dropped at the end.
    log=$(mktemp)
    start=$(mktemp)
    trap 'rm -f "$log" "$start"' EXIT
    export CLANG_TIDY_CACHE_DIR="$cache" CLANG_TIDY_CACHE_BINARY=clang-tidy-21 \
        CLANG_TIDY_CACHE_SCAN_DEPS=clang-scan-deps-21 CLANG_TIDY_CACHE_LOG="$log"
    tidy_args=(-clang-tidy-binary "$PWD/scripts/clang_tidy_cache.py")
fi

for preset in linux stm32f405; do
    step "clang-tidy, preset $preset"
    build="cpp/build/$preset"
    quiet cmake --preset "$preset" -S cpp
    # The headers nanopb makes from the .proto files: the sources include them, and a fresh
    # build folder, as in the CI, has none.
    quiet cmake --build "$build" --target quadrille-nanopb

    # clang does not know where the cross compiler keeps its headers: it is told, in the order
    # the compiler searches them.
    extra_args=()
    if [[ $preset == stm32f405 ]]; then
        # The headers of clang itself first: arm_acle.h of GCC uses builtins clang does not know.
        extra_args+=("-extra-arg=-isystem$(clang-21 -print-resource-dir)/include")
        compiler=$(sed -n 's/^set(CMAKE_CXX_COMPILER "\(.*\)")$/\1/p' \
            "$build"/CMakeFiles/*/CMakeCXXCompiler.cmake)
        flags=$(sed -n 's/^CMAKE_CXX_FLAGS:[A-Z]*=//p' "$build/CMakeCache.txt")
        # shellcheck disable=SC2086 # the flags are a list of words
        while read -r dir; do
            extra_args+=("-extra-arg=-isystem$dir")
        done < <("$compiler" $flags -std=c++20 -E -x c++ - -v < /dev/null 2>&1 \
            | sed -n '/#include <...> search starts here:/,/End of search list./p' \
            | sed -n 's/^ //p')
    fi

    if ! $fix; then
        : > "$log"
    fi
    run-clang-tidy-21 -p "$build" -quiet -warnings-as-errors='*' "${extra_args[@]}" \
        "${tidy_args[@]}" "$PWD/cpp/(app|check|lib|node)/" || status=1
    if ! $fix; then
        printf '%s files from the cache, %s run\n' \
            "$(grep -c '^hit ' "$log" || true)" "$(grep -c '^run ' "$log" || true)"
    fi
done

# Only after a run that passes, which used every entry still valid: the cache then holds the clean
# files of the tree it last linted, and does not grow from run to run.
if ! $fix && ((status == 0)); then
    find "$cache" -type f ! -newer "$start" -delete
fi

exit "$status"
