#!/usr/bin/env bash
# SEGGER J-Link tools in the devcontainer, which flash and debug the flight controller board.
#
# Not in the image: SEGGER's licence forbids redistributing them, and the image is public. Each
# developer downloads them, which accepts the licence, and this script installs them:
#
# 1. download: into .devcontainer/downloads/ (gitignored), in the repository mounted from the
#    host, so the archive survives rebuilds; skipped when it is already there;
# 2. install: under /opt/SEGGER, in the container, lost at each rebuild; skipped when this
#    version is already installed.
#
# Usage:
#   .devcontainer/jlink.sh                  download if needed, accepting SEGGER's licence
#                                           (https://www.segger.com/purchase/licensing/), install
#   .devcontainer/jlink.sh --installed-only install only if already downloaded, never download
#                                           (postStartCommand, after a rebuild)
#
# The probe needs nothing more here: /dev is mounted live and raw USB is allowed
# (docker-compose.yml). Its permissions come from the host's udev rules.
set -euo pipefail

# The latest on https://www.segger.com/downloads/jlink/ when bumped.
VERSION=V998

name="JLink_Linux_${VERSION}_x86_64"
downloads="$(cd "$(dirname "$0")" && pwd)/downloads"
archive="$downloads/$name.tgz"
root=/opt/SEGGER

if [ "$(readlink "$root/JLink" 2>/dev/null)" = "$root/$name" ]; then
    echo "J-Link $VERSION already installed."
    exit 0
fi

if [ ! -f "$archive" ]; then
    if [ "${1:-}" = --installed-only ]; then
        echo "J-Link not downloaded, not installed. To get it: .devcontainer/jlink.sh"
        exit 0
    fi
    echo "Downloading J-Link $VERSION, accepting SEGGER's licence..."
    mkdir -p "$downloads"
    # The POST body accepts the licence; a plain GET returns the download page.
    curl -fSL -X POST -d accept_license_agreement=accepted -o "$archive.part" \
        "https://www.segger.com/downloads/jlink/$name.tgz"
    # A retired version does not 404: SEGGER answers 200 with an HTML page.
    if ! gzip -t "$archive.part" 2>/dev/null; then
        rm -f "$archive.part"
        echo "ERROR: no archive for J-Link $VERSION: SEGGER has likely retired it." >&2
        echo "Set VERSION in $0 to the latest on https://www.segger.com/downloads/jlink/" >&2
        exit 1
    fi
    mv "$archive.part" "$archive"
fi

echo "Installing J-Link $VERSION in $root..."
sudo mkdir -p "$root"
sudo tar -xzf "$archive" -C "$root"
# -n replaces the link to a former version instead of following it.
sudo ln -sfn "$root/$name" "$root/JLink"
for tool in "$root/JLink"/JLink*; do
    [ -f "$tool" ] && [ -x "$tool" ] && sudo ln -sf "$tool" /usr/local/bin/
done
echo "J-Link $VERSION installed: $(command -v JLinkExe)"
