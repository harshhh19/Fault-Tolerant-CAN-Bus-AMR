#!/usr/bin/env bash
# One entry point for Linux (CachyOS/Arch/Ubuntu/...) and Windows (inside WSL2).
#   ./dev.sh            build if needed, start, open a shell      (same as: shell)
#   ./dev.sh build [--no-cache]
#   ./dev.sh up | down | status
#   ./dev.sh exec <cmd...>      run a command in the running container
#   ./dev.sh doctor [--sim]     host checks + in-container self test
# Env switches: AMR_HW=0 (no privileged/dev passthrough), AMR_GPU=auto|nvidia|none
set -euo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"

IMAGE=amr-dev:jazzy
SVC=amr
is_wsl() { grep -qi microsoft /proc/version 2>/dev/null; }
gid_of() { getent group "$1" 2>/dev/null | cut -d: -f3; }
die() { echo "error: $*" >&2; exit 1; }

command -v docker >/dev/null || die "docker not found. Linux: install docker + docker-compose. Windows: install Docker Desktop (WSL2 backend), then run this inside WSL."
docker compose version >/dev/null 2>&1 || die "'docker compose' (v2 plugin) not found."
docker info >/dev/null 2>&1 || die "cannot reach the Docker daemon (is it running? are you in the 'docker' group?)."

# ---- host facts -> .env (so plain `docker compose` also works) --------------
serial_gid=$(gid_of dialout || true); [ -n "${serial_gid:-}" ] || serial_gid=$(gid_of uucp || true)
cat > .env <<EOF
HOST_UID=$(id -u)
HOST_GID=$(id -g)
GID_VIDEO=$(gid_of video || echo 44)
GID_RENDER=$(gid_of render || echo 109)
GID_SERIAL=${serial_gid:-20}
GID_INPUT=$(gid_of input || echo 104)
EOF

# ---- choose compose overlays --------------------------------------------------
FILES=(-f compose.yaml)
[ "${AMR_HW:-1}" != "0" ] && FILES+=(-f compose.hw.yaml)
gpu_note="software/Mesa"
if is_wsl; then
  FILES+=(-f compose.wslg.yaml); gpu_note="WSLg (D3D12)"
else
  want=${AMR_GPU:-auto}
  if [ "$want" = "auto" ] && command -v nvidia-smi >/dev/null 2>&1 \
     && { docker info 2>/dev/null | grep -qi nvidia || command -v nvidia-ctk >/dev/null 2>&1; }; then want=nvidia; fi
  if [ "$want" = "nvidia" ]; then FILES+=(-f compose.nvidia.yaml); gpu_note="NVIDIA"; fi
fi
dc() { docker compose "${FILES[@]}" "$@"; }

allow_x11() {
  if ! is_wsl && [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null 2>&1 || echo "warning: xhost failed; GUI apps may not open"
  fi
}
ensure_image() { docker image inspect "$IMAGE" >/dev/null 2>&1 || dc build; }
ensure_up() { ensure_image; allow_x11; dc up -d; }

cmd=${1:-shell}; [ $# -gt 0 ] && shift || true
case "$cmd" in
  build)  dc build "$@" ;;
  up)     ensure_up; echo "up (GPU: $gpu_note). Enter with: ./dev.sh" ;;
  down)   dc down "$@" ;;
  status) dc ps ;;
  shell)  ensure_up; dc exec "$SVC" bash ;;
  exec)   [ $# -gt 0 ] || die "usage: ./dev.sh exec <command...>"; ensure_up; dc exec "$SVC" bash -c '"$@"' _ "$@" ;;
  doctor)
    echo "host: $(is_wsl && echo WSL2 || uname -sr) | GPU mode: $gpu_note | hw passthrough: ${AMR_HW:-1}"
    if ! is_wsl && [ "$gpu_note" = "software/Mesa" ] && command -v nvidia-smi >/dev/null 2>&1; then
      echo "note: NVIDIA GPU present but nvidia-container-toolkit not detected -> GUI will use software rendering."
    fi
    ensure_up
    dc exec "$SVC" amr-selftest "$@" ;;
  *) sed -n '2,9p' "$0"; exit 1 ;;
esac
