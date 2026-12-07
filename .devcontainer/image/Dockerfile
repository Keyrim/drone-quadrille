# Toolchain image of quadrille: every toolchain of cpp/ (host GCC, arm-none-eabi, ESP-IDF),
# CMake, LLVM for the linters of cpp/, and Gazebo for the simulation. The CI jobs run in it, and
# the devcontainer opens it.
#
# This directory is the whole build context, and its git tree hash is the image tag: a change
# here builds a new image, a change anywhere else does not.
#
# Layers go from the most stable to the most volatile, so that a change rebuilds as little as
# possible. Where a change goes:
# - a compiler, a build tool, a system library: the apt layer of its kind below;
# - the version of clang-format and clang-tidy: the LLVM layer;
# - a library the code links against, or a comfort tool: the "volatile" apt layer;
# - a linter of the CI: the linters layer;
# - a user setting or an environment variable for the shell: the last layer.
#
# Every tool installs system-wide: the CI jobs run as root, the devcontainer as `dev`.

ARG UBUNTU_VERSION=26.04

FROM ubuntu:${UBUNTU_VERSION}

# Bumped deliberately, one at a time. The sha256 is the `digest` of the release asset.
ARG ESP_IDF_VERSION=v6.1.1
ARG ESP_IDF_SHA256=07572e75dd4ea96aea493af1614f3314ea90c5e205259b485d2c809e8d45986d
ARG ESP_IDF_TARGET=esp32c3
ARG DEBIAN_FRONTEND=noninteractive

LABEL org.opencontainers.image.source="https://github.com/Keyrim/drone-quadrille"
LABEL org.opencontainers.image.description="quadrille toolchain: GCC, arm-none-eabi, ESP-IDF, CMake, Gazebo"

# gcc-arm-none-eabi ships newlib and libstdc++ for every ARM core. The STM32F405 is a
# Cortex-M4F built hard-float (thumb/v7e-m+fp/hard): dpkg skips the other multilibs.
RUN printf '%s\n' \
    'path-exclude=/usr/lib/arm-none-eabi/newlib/arm/*' \
    'path-exclude=/usr/lib/arm-none-eabi/newlib/thumb/*' \
    'path-include=/usr/lib/arm-none-eabi/newlib/thumb/v7e-m+fp' \
    'path-include=/usr/lib/arm-none-eabi/newlib/thumb/v7e-m+fp/hard*' \
    'path-exclude=/usr/lib/gcc/arm-none-eabi/*/arm/*' \
    'path-exclude=/usr/lib/gcc/arm-none-eabi/*/thumb/*' \
    'path-include=/usr/lib/gcc/arm-none-eabi/*/thumb/v7e-m+fp' \
    'path-include=/usr/lib/gcc/arm-none-eabi/*/thumb/v7e-m+fp/hard*' \
    'path-exclude=/usr/include/newlib/c++/*/arm-none-eabi/arm/*' \
    'path-exclude=/usr/include/newlib/c++/*/arm-none-eabi/thumb/*' \
    'path-include=/usr/include/newlib/c++/*/arm-none-eabi/thumb/v7e-m+fp' \
    'path-include=/usr/include/newlib/c++/*/arm-none-eabi/thumb/v7e-m+fp/hard*' \
    > /etc/dpkg/dpkg.cfg.d/arm-none-eabi-multilib

# Compilers and build tools: host GCC, arm-none-eabi, CMake, Ninja, ccache, and what ESP-IDF
# needs from the system. protobuf-compiler and python3-protobuf: the generator of nanopb runs
# with the system python3 and needs the protobuf module and protoc. zstd: actions/cache compresses with it when it is on the PATH.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential ccache cmake ninja-build pkg-config \
        gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib \
        gdb-multiarch \
        bison flex gperf libffi-dev libssl-dev libusb-1.0-0 dfu-util \
        python3 python3-pip python3-venv \
        protobuf-compiler python3-protobuf \
        ca-certificates curl gnupg git unzip xz-utils zstd sudo locales \
    && locale-gen C.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

# LLVM 21: clang-format and clang-tidy, which scripts/lint-cpp.sh runs, and clangd for the editor.
# The version cpp/.clang-format and cpp/.clang-tidy are written for, those of ACT-Cpp-Packages:
# bumped with them. The unversioned names point at it, so that a command typed by hand runs the
# same binary as the CI.
ARG LLVM_VERSION=21
RUN apt-get update && apt-get install -y --no-install-recommends \
        clang-format-${LLVM_VERSION} clang-tidy-${LLVM_VERSION} clangd-${LLVM_VERSION} \
    && rm -rf /var/lib/apt/lists/* \
    && for tool in clang-format clang-tidy run-clang-tidy clangd; do \
           ln -sf "/usr/bin/${tool}-${LLVM_VERSION}" "/usr/bin/${tool}"; \
       done \
    && clang-tidy --version | head -n 2

# Gazebo Jetty, from the OSRF repository (signed by its keyring, no script piped to a shell).
RUN curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && . /etc/os-release \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable ${VERSION_CODENAME} main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y --no-install-recommends gz-jetty \
    && rm -rf /var/lib/apt/lists/* \
    && gz sim --versions

# ESP-IDF, from the release zip: it bundles every submodule, one download instead of dozens of
# clones that GitHub rate-limits. Only the target of the Wi-Fi module is installed.
ENV IDF_PATH=/opt/esp-idf \
    IDF_TOOLS_PATH=/opt/espressif
RUN curl -fsSL -o /tmp/idf.zip \
        "https://github.com/espressif/esp-idf/releases/download/${ESP_IDF_VERSION}/esp-idf-${ESP_IDF_VERSION}.zip" \
    && echo "${ESP_IDF_SHA256}  /tmp/idf.zip" | sha256sum -c - \
    && unzip -q /tmp/idf.zip -x "esp-idf-${ESP_IDF_VERSION}/.git/*" -d /opt \
    && mv "/opt/esp-idf-${ESP_IDF_VERSION}" "${IDF_PATH}" \
    && rm /tmp/idf.zip \
    && "${IDF_PATH}/install.sh" "${ESP_IDF_TARGET}" \
    && rm -rf "${IDF_TOOLS_PATH}/dist" /root/.cache/pip \
    && chmod -R a+rX "${IDF_TOOLS_PATH}" "${IDF_PATH}"

# gh, from GitHub's repository: Ubuntu's lags behind.
RUN curl -fsSL https://cli.github.com/packages/githubcli-archive-keyring.gpg \
        -o /usr/share/keyrings/githubcli-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/githubcli-archive-keyring.gpg] https://cli.github.com/packages stable main" \
        > /etc/apt/sources.list.d/github-cli.list \
    && apt-get update && apt-get install -y --no-install-recommends gh \
    && rm -rf /var/lib/apt/lists/*

# Volatile: comfort and diagnostic tools, and the libraries the code links against.
# Audio (Claude Code's voice mode): ALSA's default device goes to the host's sound server,
# PulseAudio or PipeWire, through the socket PULSE_SERVER names (host.yml), never /dev/snd,
# which is busy whenever a host application records. arecord tests that path.
RUN apt-get update && apt-get install -y --no-install-recommends \
        less nano usbutils picocom openocd \
        libasound2-plugins alsa-utils \
    && rm -rf /var/lib/apt/lists/* \
    && printf 'pcm.!default pulse\nctl.!default pulse\n' > /etc/asound.conf

# SSH into the devcontainer, for a client that only speaks SSH (Claude Code's SSH
# environments): sshd runs per connection through `docker exec`, never as a daemon.
RUN apt-get update && apt-get install -y --no-install-recommends openssh-server \
    && rm -rf /var/lib/apt/lists/*
COPY sshd-devcontainer.conf /etc/ssh/sshd_config.d/devcontainer.conf
COPY --chmod=755 sshd-stdio /usr/local/bin/sshd-stdio

# Linters of the CI, which developers run before pushing (scripts/). markdownlint-cli2 is pinned:
# a new version may add rules, which would fail the CI with no change to the docs.
ARG MARKDOWNLINT_CLI2_VERSION=0.24.0
RUN apt-get update && apt-get install -y --no-install-recommends nodejs npm \
    && rm -rf /var/lib/apt/lists/* \
    && npm install --global --no-fund --no-audit "markdownlint-cli2@${MARKDOWNLINT_CLI2_VERSION}" \
    && npm cache clean --force \
    && markdownlint-cli2 --help | head -n 1

# The devcontainer user. Ubuntu's own `ubuntu` user takes uid 1000: it goes, so that `dev`
# matches the uid of most hosts and the bind-mounted repository stays writable.
RUN userdel -r ubuntu 2>/dev/null || true \
    && useradd --create-home --uid 1000 --shell /bin/bash --groups dialout,plugdev dev \
    && echo 'dev ALL=(ALL) NOPASSWD: ALL' > /etc/sudoers.d/dev \
    && echo "alias get_idf='. ${IDF_PATH}/export.sh'" >> /home/dev/.bashrc \
    && install -d -o dev -g dev /home/dev/.local /home/dev/.local/bin /home/dev/.local/share \
        /home/dev/.tool-config /home/dev/.tool-config/claude /home/dev/.tool-config/gh

# ~/.tool-config is the mount point of the devcontainer's config volume (docker-compose.yml).
# Created here, owned by dev: Docker fills a new volume from the image, owner included, and a
# mount point missing from the image gives a volume owned by root. ~/.local/bin holds the
# Claude Code launcher, installed by the devcontainer.
ENV LANG=C.UTF-8 LC_ALL=C.UTF-8 \
    PATH=/home/dev/.local/bin:${PATH}
