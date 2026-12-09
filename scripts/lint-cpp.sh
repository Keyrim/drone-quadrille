#!/usr/bin/env bash
# Lints the C++ of cpp/, as the CI does (rules/coding-rules/cpp.md):
# - clang-format, on every C++ file of cpp/ that git tracks (CPP-1);
# - clang-tidy, on every C++ file of cpp/ built by the presets linux and stm32f405, with the
#   compile database of each (CPP-2, CPP-3). esp32c3 is left out: clang does not know some of the
#   flags of the compiler of ESP-IDF.
# The configurations are cpp/.clang-format and cpp/.clang-tidy, those of ACT-Cpp-Packages.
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

for preset in linux stm32f405; do
    step "clang-tidy, preset $preset"
    build="cpp/build/$preset"
    cmake --preset "$preset" -S cpp > /dev/null
    # The headers nanopb makes from the .proto files: the sources include them, and a fresh
    # build folder, as in the CI, has none.
    cmake --build "$build" --target quadrille-nanopb > /dev/null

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

    fix_args=()
    if $fix; then
        fix_args=(-fix -format)
    fi

    run-clang-tidy-21 -p "$build" -quiet -warnings-as-errors='*' "${extra_args[@]}" \
        "${fix_args[@]}" "$PWD/cpp/(app|check|lib|node)/" || status=1
done

exit "$status"
