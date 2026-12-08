#!/usr/bin/env bash
# SO-101 macOS Apple Silicon LeRobot environment verifier & workflow command helper.
#
# Modes:
#   --check-env   Read-only check of macOS arch, Xcode CLT, Python 3.12+, uv, USB ports, and LeRobot
#   --commands    Print copy-paste LeRobot calibrate / teleop / record / train ACT commands
#   --install     Opt-in install of Hugging Face LeRobot [feetech] via uv into LEROBOT_DIR
#   --help        Show usage

set -euo pipefail

if [[ -n "${BASH_VERSION:-}" ]]; then
  SCRIPT_PATH="${BASH_SOURCE[0]:-$0}"
else
  SCRIPT_PATH="$0"
fi
LEROBOT_DIR="${LEROBOT_DIR:-$HOME/src/lerobot}"
DEFAULT_LEROBOT_REF="v0.5.0"
LEROBOT_REF="${LEROBOT_REF:-${DEFAULT_LEROBOT_REF}}"
MODE="check"
MODE_FLAG="--check-env"
MODE_SET=0

usage() {
  cat <<'EOF'
Usage: setup_lerobot_mac.sh [--check-env | --commands | --install | --help]

Options:
  --check-env   Read-only inspection of Apple Silicon toolchain, Python 3.12+, USB serial devices, and LeRobot.
  --commands    Print copy-paste SO-101 LeRobot commands (ID setup, calibrate, teleop, record, ACT train).
  --install     Clone & install huggingface/lerobot with [feetech] extras into $LEROBOT_DIR (default: ~/src/lerobot).
                Defaults to pinned release tag LEROBOT_REF=v0.5.0 (set LEROBOT_REF=main to opt into moving HEAD).
  --help, -h    Show this help message.
EOF
}

set_mode() {
  local requested="$1"
  local flag="$2"
  if [[ "${MODE_SET}" -eq 1 && "${MODE}" != "${requested}" ]]; then
    echo "Error: conflicting mode flags (${MODE_FLAG} and ${flag}); specify only one mode." >&2
    usage >&2
    exit 2
  fi
  MODE="${requested}"
  MODE_FLAG="${flag}"
  MODE_SET=1
}

check_env() {
  local os_name arch py_ver
  local warn_count=0
  os_name="$(uname -s)"
  arch="$(uname -m)"

  echo "=== SO-101 macOS LeRobot Environment Check (Read-Only) ==="
  echo "OS / Arch       : ${os_name} / ${arch}"
  if [[ "${os_name}" == "Darwin" ]]; then
    if command -v sw_vers >/dev/null 2>&1; then
      echo "macOS Version   : $(sw_vers -productVersion) (build $(sw_vers -buildVersion))"
    fi
    if [[ "${arch}" == "arm64" ]]; then
      echo "[OK] Apple Silicon (arm64) detected — PyTorch MPS backend available for local ACT training."
    else
      echo "[INFO] Non-arm64 macOS (${arch}) — MPS acceleration may be unavailable."
    fi
  else
    echo "[INFO] Non-macOS host (${os_name}); serial ports may use /dev/ttyACM* instead of /dev/tty.usbmodem*."
  fi

  echo ""
  echo "--- Core Toolchain ---"
  if [[ "${os_name}" == "Darwin" ]]; then
    if xcode-select -p >/dev/null 2>&1; then
      echo "[OK] Xcode CLT  : $(xcode-select -p)"
    else
      echo "[WARN] Xcode Command Line Tools not installed (run: xcode-select --install)."
      warn_count=$((warn_count + 1))
    fi
  fi

  if command -v python3 >/dev/null 2>&1; then
    if py_ver="$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}.{sys.version_info.micro}")' 2>/dev/null)"; then
      echo "[OK] python3    : ${py_ver} ($(command -v python3))"
      if python3 -c 'import sys; raise SystemExit(0 if sys.version_info >= (3, 12) else 1)' 2>/dev/null; then
        echo "[OK] Python >= 3.12 requirement satisfied (upstream LeRobot requires >=3.12)."
      else
        echo "[WARN] Python < 3.12 detected; upstream LeRobot requires Python >= 3.12 (provision via uv venv --python 3.12)."
        warn_count=$((warn_count + 1))
      fi
    else
      echo "[WARN] python3 shim failed (install Xcode CLT or provision Python 3.12+ via uv)."
      warn_count=$((warn_count + 1))
    fi
  else
    echo "[WARN] python3 not found on PATH."
    warn_count=$((warn_count + 1))
  fi

  local tool
  for tool in uv git ffmpeg; do
    if command -v "${tool}" >/dev/null 2>&1; then
      echo "[OK] ${tool}      : $(command -v "${tool}")"
    else
      echo "[INFO] ${tool}    : not found on PATH (optional/recommended)"
    fi
  done

  echo ""
  echo "--- USB Serial Ports (Waveshare Bus Servo Adapter A) ---"
  local found_ports=0
  local port
  if [[ -n "${ZSH_VERSION:-}" ]]; then
    setopt local_options null_glob
  elif [[ -n "${BASH_VERSION:-}" ]]; then
    local _prev_nullglob _prev_failglob
    _prev_nullglob="$(shopt -p nullglob || true)"
    _prev_failglob="$(shopt -p failglob || true)"
    shopt -u failglob
    shopt -s nullglob
  fi
  for port in /dev/tty.usbmodem* /dev/cu.usbmodem* /dev/tty.usbserial* /dev/cu.usbserial* /dev/ttyACM*; do
    [[ -e "${port}" ]] || continue
    found_ports=1
    if [[ -r "${port}" && -w "${port}" ]]; then
      echo "[OK] ${port} (readable & writable)"
    else
      echo "[WARN] ${port} exists but lacks rw permission for current user ($(id -un))"
      warn_count=$((warn_count + 1))
    fi
  done
  if [[ -n "${BASH_VERSION:-}" ]]; then
    eval "${_prev_failglob}"
    eval "${_prev_nullglob}"
  fi
  if [[ "${found_ports}" -eq 0 ]]; then
    echo "[INFO] No USB serial servo adapters currently connected."
    echo "       Expected on macOS once plugged in: /dev/tty.usbmodem* (ensure data-capable USB-C cable + USB jumper)."
  fi

  echo ""
  echo "--- LeRobot CLI Availability ---"
  local lr_cmd
  local any_lr=0
  for lr_cmd in lerobot-find-port lerobot-setup-motors lerobot-calibrate lerobot-teleoperate lerobot-record lerobot-train; do
    if command -v "${lr_cmd}" >/dev/null 2>&1; then
      echo "[OK] ${lr_cmd} : $(command -v "${lr_cmd}")"
      any_lr=1
    elif [[ -x "${LEROBOT_DIR}/.venv/bin/${lr_cmd}" ]]; then
      echo "[OK] ${lr_cmd} : ${LEROBOT_DIR}/.venv/bin/${lr_cmd}"
      any_lr=1
    fi
  done
  if [[ "${any_lr}" -eq 0 ]]; then
    echo "[INFO] LeRobot CLI not installed yet. Run --commands for setup steps or --install to bootstrap via uv."
  fi

  echo ""
  echo "Read-only check complete (warnings: ${warn_count}). Run '${SCRIPT_PATH} --commands' for copy-paste SO-101 LeRobot workflow commands."
  if [[ "${warn_count}" -gt 0 ]]; then
    return 1
  fi
  return 0
}

print_commands() {
  cat <<'EOF'
=== SO-101 macOS LeRobot Copy-Paste Workflow ===

# 0. Install LeRobot with Feetech STS3215 support (Python 3.12+ via uv — upstream v0.5.0+ requires >=3.12)
#    Pinned to release tag v0.5.0 by default for reproducible CLI flags; set LEROBOT_REF=main to opt into moving HEAD.
export LEROBOT_REF="${LEROBOT_REF:-v0.5.0}"
git clone ${LEROBOT_REF:+--branch="$LEROBOT_REF"} https://github.com/huggingface/lerobot.git "${LEROBOT_DIR:-$HOME/src/lerobot}"
cd "${LEROBOT_DIR:-$HOME/src/lerobot}"
uv venv --allow-existing --python 3.12
source .venv/bin/activate
uv pip install -e ".[feetech]"

# 1. Discover USB serial ports (plug ONE Waveshare adapter at a time)
lerobot-find-port
export FOLLOWER_PORT="/dev/tty.usbmodemFOLLOWER"
export LEADER_PORT="/dev/tty.usbmodemLEADER"

# 2. Assign servo IDs — STRICTLY 1 MOTOR AT A TIME (all new servos ship as ID 1!)
#    Verify 5V/5A PSU (NEVER 12V) and exact upstream so101.mdx variant sticker before plugging each servo:
#      Follower J1-J6: C001 (1/345)
#      Leader   J1 shoulder_pan: C044 (1/191) | J2 shoulder_lift: C001 (1/345) | J3 elbow_flex: C044 (1/191) | J4-J6: C046 (1/147)
lerobot-setup-motors \
  --robot.type=so101_follower \
  --robot.port="${FOLLOWER_PORT}"

lerobot-setup-motors \
  --teleop.type=so101_leader \
  --teleop.port="${LEADER_PORT}"

# 3. Calibrate leader and follower zero positions & joint ranges (bases clamped to desk!)
lerobot-calibrate \
  --teleop.type=so101_leader \
  --teleop.port="${LEADER_PORT}" \
  --teleop.id=so101_leader_1

lerobot-calibrate \
  --robot.type=so101_follower \
  --robot.port="${FOLLOWER_PORT}" \
  --robot.id=so101_follower_1

# 4. Live teleoperation verification (verify smooth tracking, zero cable snag)
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port="${FOLLOWER_PORT}" \
  --robot.id=so101_follower_1 \
  --teleop.type=so101_leader \
  --teleop.port="${LEADER_PORT}" \
  --teleop.id=so101_leader_1

# 5. Discover USB UVC camera index, log into Hugging Face Hub, & record ~50 demonstrations
#    (For offline/local-only recording without Hub upload, skip hf auth login, set HF_USER="local",
#     and append --dataset.push_to_hub=false to lerobot-record.)
lerobot-find-cameras opencv
hf auth login
HF_USER="$(NO_COLOR=1 hf auth whoami | awk -F': *' 'NR==1 {print $2}')"
export HF_USER

lerobot-record \
  --robot.type=so101_follower \
  --robot.port="${FOLLOWER_PORT}" \
  --robot.id=so101_follower_1 \
  --robot.cameras="{ front: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}" \
  --teleop.type=so101_leader \
  --teleop.port="${LEADER_PORT}" \
  --teleop.id=so101_leader_1 \
  --dataset.repo_id="${HF_USER}/so101_narrow_task" \
  --dataset.num_episodes=50 \
  --dataset.single_task="Pick up the target piece and place it on the goal square"
# Offline/local alternative: add --dataset.push_to_hub=false

# 6. Train ACT imitation-learning policy on Apple Silicon (MPS)
#    Upstream lerobot-train pushes checkpoints by default and requires --policy.repo_id unless
#    --policy.push_to_hub=false is passed for local-only training.
lerobot-train \
  --dataset.repo_id="${HF_USER}/so101_narrow_task" \
  --policy.type=act \
  --policy.repo_id="${HF_USER}/so101_act_narrow_task" \
  --output_dir="outputs/train/so101_act_narrow_task" \
  --policy.device=mps
# Offline/local alternative: replace --policy.repo_id=... with --policy.push_to_hub=false
EOF
}

install_lerobot() {
  if ! command -v git >/dev/null 2>&1; then
    echo "Error: git is required for --install." >&2
    exit 1
  fi
  if ! command -v uv >/dev/null 2>&1; then
    echo "Error: uv is required for --install (https://docs.astral.sh/uv/)." >&2
    exit 1
  fi

  echo "Target LeRobot ref: ${LEROBOT_REF} (default: ${DEFAULT_LEROBOT_REF}; override with LEROBOT_REF=main)"
  if [[ ! -d "${LEROBOT_DIR}/.git" ]]; then
    mkdir -p "$(dirname "${LEROBOT_DIR}")"
    if [[ -n "${LEROBOT_REF}" ]]; then
      git clone --branch="${LEROBOT_REF}" https://github.com/huggingface/lerobot.git "${LEROBOT_DIR}"
    else
      git clone https://github.com/huggingface/lerobot.git "${LEROBOT_DIR}"
    fi
  else
    echo "Using existing LeRobot clone at ${LEROBOT_DIR}"
    if [[ -n "${LEROBOT_REF}" ]]; then
      echo "Checking out pinned LEROBOT_REF=${LEROBOT_REF}"
      git -C "${LEROBOT_DIR}" fetch --tags
      git -C "${LEROBOT_DIR}" checkout "${LEROBOT_REF}"
    fi
  fi

  cd "${LEROBOT_DIR}"
  uv venv --allow-existing --python 3.12
  uv pip install --python "${LEROBOT_DIR}/.venv/bin/python" -e ".[feetech]"
  echo "LeRobot [feetech] installed in ${LEROBOT_DIR}/.venv"
  echo "Activate with: source \"${LEROBOT_DIR}/.venv/bin/activate\""
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --check-env)
      set_mode "check" "$1"
      shift
      ;;
    --commands)
      set_mode "commands" "$1"
      shift
      ;;
    --install)
      set_mode "install" "$1"
      shift
      ;;
    --help|-h)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

case "${MODE}" in
  check)
    check_env
    ;;
  commands)
    print_commands
    ;;
  install)
    install_lerobot
    ;;
esac
