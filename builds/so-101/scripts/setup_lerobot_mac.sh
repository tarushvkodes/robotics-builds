#!/usr/bin/env bash
# SO-101 macOS Apple Silicon LeRobot environment verifier & workflow command helper.
#
# Modes:
#   --check-env   Read-only check of macOS arch, Python 3.11+, uv, USB serial ports, and LeRobot
#   --commands    Print copy-paste LeRobot calibrate / teleop / record / train ACT commands
#   --install     Opt-in install of Hugging Face LeRobot [feetech] via uv into LEROBOT_DIR
#   --help        Show usage

set -euo pipefail

LEROBOT_DIR="${LEROBOT_DIR:-$HOME/src/lerobot}"
MODE="check"

usage() {
  cat <<'EOF'
Usage: setup_lerobot_mac.sh [--check-env | --commands | --install | --help]

Options:
  --check-env   Read-only inspection of Apple Silicon toolchain, USB serial devices, and LeRobot.
  --commands    Print copy-paste SO-101 LeRobot commands (ID setup, calibrate, teleop, record, ACT train).
  --install     Clone & install huggingface/lerobot with [feetech] extras into $LEROBOT_DIR (default: ~/src/lerobot).
  --help, -h    Show this help message.
EOF
}

check_env() {
  local os_name arch py_ver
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
      echo "[WARN] Non-arm64 macOS (${arch}) — MPS acceleration may be unavailable."
    fi
  else
    echo "[WARN] Non-macOS host (${os_name}); serial ports may use /dev/ttyACM* instead of /dev/tty.usbmodem*."
  fi

  echo ""
  echo "--- Core Toolchain ---"
  if command -v python3 >/dev/null 2>&1; then
    py_ver="$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}.{sys.version_info.micro}")')"
    echo "[OK] python3    : ${py_ver} ($(command -v python3))"
    if python3 -c 'import sys; raise SystemExit(0 if sys.version_info >= (3, 11) else 1)'; then
      echo "[OK] Python >= 3.11 requirement satisfied."
    else
      echo "[WARN] Python < 3.11 detected; use uv to provision Python 3.11 or 3.12 for LeRobot."
    fi
  else
    echo "[WARN] python3 not found on PATH."
  fi

  for tool in uv git ffmpeg; do
    if command -v "${tool}" >/dev/null 2>&1; then
      echo "[OK] ${tool}      : $(command -v "${tool}")"
    else
      echo "[INFO] ${tool}    : not found on PATH (optional/recommended)"
    fi
  done

  if [[ "${os_name}" == "Darwin" ]]; then
    if xcode-select -p >/dev/null 2>&1; then
      echo "[OK] Xcode CLT  : $(xcode-select -p)"
    else
      echo "[WARN] Xcode Command Line Tools not installed (run: xcode-select --install)."
    fi
  fi

  echo ""
  echo "--- USB Serial Ports (Waveshare Bus Servo Adapter A) ---"
  local found_ports=0
  local port
  for pattern in /dev/tty.usbmodem* /dev/cu.usbmodem* /dev/tty.usbserial* /dev/cu.usbserial* /dev/ttyACM*; do
    for port in ${pattern}; do
      if [[ -e "${port}" ]]; then
        found_ports=1
        if [[ -r "${port}" && -w "${port}" ]]; then
          echo "[OK] ${port} (readable & writable)"
        else
          echo "[WARN] ${port} exists but lacks rw permission for current user ($(id -un))"
        fi
      fi
    done
  done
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
  echo "Read-only check complete. Run '$0 --commands' for copy-paste SO-101 LeRobot workflow commands."
}

print_commands() {
  cat <<'EOF'
=== SO-101 macOS LeRobot Copy-Paste Workflow ===

# 0. Install LeRobot with Feetech STS3215 support (Python 3.11+ via uv)
git clone https://github.com/huggingface/lerobot.git "${LEROBOT_DIR:-$HOME/src/lerobot}"
cd "${LEROBOT_DIR:-$HOME/src/lerobot}"
uv venv --python 3.11
source .venv/bin/activate
uv pip install -e ".[feetech]"

# 1. Discover USB serial ports (plug ONE Waveshare adapter at a time)
lerobot-find-port
export FOLLOWER_PORT="/dev/tty.usbmodemFOLLOWER"
export LEADER_PORT="/dev/tty.usbmodemLEADER"

# 2. Assign servo IDs — STRICTLY 1 MOTOR AT A TIME (all new servos ship as ID 1!)
#    Verify 5V/5A PSU (NEVER 12V) and exact C001/C044/C046 variant sticker before plugging each servo.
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

# 5. Discover USB UVC camera index & record ~50 demonstrations of a narrow task
lerobot-find-cameras opencv
export HF_USER="<your_hf_username>"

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

# 6. Train ACT imitation-learning policy on Apple Silicon (MPS)
lerobot-train \
  --dataset.repo_id="${HF_USER}/so101_narrow_task" \
  --policy.type=act \
  --output_dir="outputs/train/so101_act_narrow_task" \
  --policy.device=mps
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

  if [[ ! -d "${LEROBOT_DIR}/.git" ]]; then
    mkdir -p "$(dirname "${LEROBOT_DIR}")"
    git clone https://github.com/huggingface/lerobot.git "${LEROBOT_DIR}"
  else
    echo "Using existing LeRobot clone at ${LEROBOT_DIR}"
  fi

  cd "${LEROBOT_DIR}"
  uv venv --python 3.11
  uv pip install --python "${LEROBOT_DIR}/.venv/bin/python" -e ".[feetech]"
  echo "LeRobot [feetech] installed in ${LEROBOT_DIR}/.venv"
  echo "Activate with: source \"${LEROBOT_DIR}/.venv/bin/activate\""
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --check-env)
      MODE="check"
      shift
      ;;
    --commands)
      MODE="commands"
      shift
      ;;
    --install)
      MODE="install"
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
