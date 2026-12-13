# Devcontainer and toolchain image <!-- omit from toc -->

Read by: anyone who builds the code, opens the devcontainer, or changes a toolchain.
Changed: when the image, its tags or the devcontainer change, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [What it is](#what-it-is)
- [First start on a machine](#first-start-on-a-machine)
- [gh and Claude Code](#gh-and-claude-code)
- [SSH](#ssh)
- [The network of the host](#the-network-of-the-host)
- [Host name, display, GPU and sound](#host-name-display-gpu-and-sound)
- [J-Link](#j-link)
- [Image tags](#image-tags)
- [Changing a toolchain](#changing-a-toolchain)
- [Running another image](#running-another-image)

## What it is

One Docker image holds every toolchain: the host GCC, `arm-none-eabi`, ESP-IDF, CMake and
Ninja, and Gazebo. It also holds what the generator of nanopb needs: `protoc` and the Python
`protobuf` module, installed by the Dockerfile. The CI jobs run in it
([ci.yml](../.github/workflows/ci.yml)), and the devcontainer opens the same image, pulled from
`ghcr.io/keyrim/drone-quadrille`, never built locally.

- [image/](image/): the image's build context, its [Dockerfile](image/Dockerfile). An image
  reaches developers once the CI built every target of `cpp/` in it.
- [docker-compose.yml](docker-compose.yml): the container, and the one place that names the
  image.
- [initialize.sh](initialize.sh): run on the host before every start, it pulls the image and
  writes `host.yml` for the display of this host.

ESP-IDF is not loaded in every shell, which it slows down: `get_idf` loads it.

## First start on a machine

The image is public: pulling it needs no `docker login`. "Reopen in Container" in VS Code. The
first pull downloads several GB and takes a few
minutes; the next starts only download what changed. Offline, the local image is used.

## gh and Claude Code

gh is in the image; Claude Code is installed in each new container, under `~/.local`, where it
updates itself. Both keep their config in one named volume, `quadrille-tool-config`, mounted
on `~/.tool-config` (`GH_CONFIG_DIR` and `CLAUDE_CONFIG_DIR` in
[docker-compose.yml](docker-compose.yml)). Log in once from inside the container:

```sh
gh auth login
claude
```

The logins survive rebuilds. The volume's name is fixed, so every clone and worktree on a
machine shares it: one login per machine. `docker volume rm quadrille-tool-config`, container
stopped, resets both.

## SSH

A client that only speaks SSH, a Claude Code SSH environment for instance, reaches the
container through `docker exec`: [sshd-stdio](image/sshd-stdio) runs `sshd` for the one
connection, on stdin/stdout. Nothing listens, on the host's network or elsewhere, and the
session gets the container's environment: logins, display, sound.

Once per machine, container started, add your public key to the config volume, where rebuilds
keep it:

```sh
docker exec -i -u dev <container> sh -c \
    'install -d -m 700 ~/.tool-config/ssh && cat >> ~/.tool-config/ssh/authorized_keys' \
    < ~/.ssh/id_ed25519.pub
```

Then, in the host's `~/.ssh/config`:

```text
Host quadrille
    User dev
    IdentityFile ~/.ssh/id_ed25519
    ProxyCommand docker exec -i -u root <container> sshd-stdio
    # The host key changes with each image, and docker exec is already the trusted channel.
    StrictHostKeyChecking no
    UserKnownHostsFile /dev/null
    LogLevel ERROR
```

`<container>` is `<folder of the clone>_devcontainer-devcontainer-1`, `docker ps` lists it: one
`Host` per clone or worktree. `ssh quadrille` tests it; the container must be running.

## The network of the host

The container runs on the network of the host (`network_mode: host` in
[docker-compose.yml](docker-compose.yml)): it has the interfaces and the routes of the
laptop. The Wi-Fi module broadcasts UDP beacons on the local network, and a container on
Docker's bridge network never hears them: the programs of the laptop, which run in the
container, must.

- The container shares the loopback of the host, so it reaches the services that listen on
  the host only, and its own listening sockets face the LAN.
- The firewall of the laptop, if one runs, must let in UDP on the port of the discovery
  (`QUADRILLE_DATALINK_PORT`, 14700) and on the ports of the data.
- The test of the whole link needs a native Linux host. WSL2 is untested: behind its NAT the
  container does not hear the local network, and its mirrored networking must be on.
- A port a program of the container listens on is a port of the host: two programs, one in the
  container and one on the host, cannot take the same port.

An existing devcontainer takes this at its next "Rebuild Container".

## Host name, display, GPU and sound

`initialize.sh` writes `host.yml` at every start, for the host it runs on. The container takes
the host's name. Gazebo's GUI shows on the host's X server, and the sound (Claude Code's
`/voice`) goes through the host's sound server, PulseAudio or PipeWire:

- WSL (a WSL kernel): the WSLg display and sound server, and the GPU through `/dev/dxg`;
- native Linux: the X socket, the `XAUTHORITY` cookie of the session, the sound server's
  socket directory, and `/dev/dri`. That directory is private to its owner: the host user must
  be uid 1000, as `dev`.

Qt runs through X11 (`QT_QPA_PLATFORM=xcb`) on both, Xwayland on a Wayland session. To test
the microphone: `arecord -d 3 /tmp/t.wav && aplay /tmp/t.wav`.

## J-Link

The SEGGER J-Link tools flash and debug the flight controller board. SEGGER's licence forbids
redistributing them, so they are not in the public image: each developer downloads them once,
which accepts the licence, from inside the container:

```sh
.devcontainer/jlink.sh
```

The archive stays in `.devcontainer/downloads/` (gitignored), on the host. The installation,
under `/opt/SEGGER`, is lost at each rebuild, and redone from that archive at the next start,
without downloading (`postStartCommand`). The version is pinned in [jlink.sh](jlink.sh).

The probe is reached through `/dev`, mounted live: one plugged in after the start is seen. Its
permissions come from the host's udev rules: the container user must be able to open
`/dev/bus/usb/*/*` of the probe (SEGGER's vendor id `1366`). Under WSL, attach the probe to WSL
from Windows first: `usbipd attach --wsl --busid <id>`.

## Image tags

- `<hash>`: the first 12 characters of the git tree hash of `image/`, built by the CI when the
  registry lacks it. Same content, same tag, on every branch.

  ```sh
  git rev-parse HEAD:.devcontainer/image | cut -c1-12
  ```

- `dev`: the image of the last green push to `main`. The CI retags it once every job passed
  in it, without rebuilding. The [promote workflow](../.github/workflows/promote.yml) retags
  another hash as `dev`, for a rollback.

## Changing a toolchain

A tool the build needs goes in the [Dockerfile](image/Dockerfile), whose header says which
layer, never in a CI script or by hand in the container. The pull request that changes it
builds its own image and runs its jobs in it; `dev` moves when it is merged.

To try a change before pushing it, build the image locally, open the devcontainer on it
([Running another image](#running-another-image)), and build every preset of `cpp/`
([build](../docs/process/build.md)):

```sh
docker build -t quadrille-toolchain:local .devcontainer/image
```

## Running another image

In `.devcontainer/.env`, copied from [.env.example](.env.example), then "Rebuild Container":

- `QUADRILLE_IMAGE=ghcr.io/keyrim/drone-quadrille:<hash>`: a pull request's image, or a local
  one (`quadrille-toolchain:local`);
- `QUADRILLE_SKIP_IMAGE_PULL=1`: no pull, with a local image.
