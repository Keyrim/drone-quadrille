#!/usr/bin/env bash
# Smoke test of the toolchain image: builds a small program with each toolchain, through CMake
# and Ninja as the code base will. An image that fails it is never promoted to `dev`.
#
# Usage, in the image: .devcontainer/image/smoke.sh
set -euo pipefail

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

step() { printf '\n=== %s\n' "$*"; }

cat > "$work/main.cpp" <<'EOF'
#include <array>
#include <concepts>
#include <cstdint>

template <std::integral T>
constexpr T sum(const std::array<T, 3>& values)
{
    T total{};
    for (const T value : values) {
        total += value;
    }
    return total;
}

int main()
{
    static_assert(sum<std::int32_t>({1, 2, 3}) == 6);
    return 0;
}
EOF

cat > "$work/CMakeLists.txt" <<'EOF'
cmake_minimum_required(VERSION 3.25)
project(smoke CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_executable(smoke main.cpp)
EOF

step "host GCC, CMake, Ninja"
cmake -S "$work" -B "$work/host" -G Ninja -DCMAKE_CXX_COMPILER_LAUNCHER=ccache
cmake --build "$work/host"
"$work/host/smoke"

step "arm-none-eabi, Cortex-M4F hard float"
cmake -S "$work" -B "$work/arm" -G Ninja \
    -DCMAKE_SYSTEM_NAME=Generic -DCMAKE_SYSTEM_PROCESSOR=arm \
    -DCMAKE_CXX_COMPILER=arm-none-eabi-g++ \
    -DCMAKE_CXX_FLAGS="-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard" \
    -DCMAKE_EXE_LINKER_FLAGS="--specs=nosys.specs"
cmake --build "$work/arm"
arm-none-eabi-readelf -A "$work/arm/smoke" | grep -q 'Tag_ABI_VFP_args: VFP registers'

step "ESP-IDF, hello_world for the Wi-Fi module"
# export.sh reads unset variables: not under `set -u`.
set +u
# shellcheck disable=SC1091
. "$IDF_PATH/export.sh" > /dev/null
set -u
cp -r "$IDF_PATH/examples/get-started/hello_world" "$work/idf"
idf.py -C "$work/idf" -B "$work/idf/build" set-target esp32c3 build

step "Gazebo"
gz sim --versions

printf '\nsmoke: every toolchain builds\n'
