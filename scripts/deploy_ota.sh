#!/usr/bin/env bash
set -euo pipefail
export PATH="$HOME/.platformio/penv/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"

# Layer 1: Build LilyGO T-Display-S3 firmware and stage firmware.bin onto the MultiFX USB-MSC FATFS volume
# so FirmwareManager::checkAndApplyUpdate() flashes on reboot without erasing NVS pedal calibration.
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ENV_NAME="lilygo-t-display-s3"
MAX_APP_BYTES=4194304  # 0x400000 (4 MB) app0 / app1 partition limit in partitions_16MB.csv
VOLUME_PATH=""
SKIP_BUILD=0
NO_EJECT=0
NO_LOG=0
ORIG_ARGS=("$@")

while [[ $# -gt 0 ]]; do
  case "$1" in
    --volume)     VOLUME_PATH="${2:?Missing mount path for --volume}"; shift 2 ;;
    --skip-build) SKIP_BUILD=1; shift ;;
    --no-eject)   NO_EJECT=1; shift ;;
    --no-log)     NO_LOG=1; shift ;;
    -h|--help)
      echo "Usage: $0 [--volume /Volumes/MULTIFX] [--skip-build] [--no-eject] [--no-log]"
      exit 0 ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2; exit 2 ;;
  esac
done

if [[ $NO_LOG -eq 0 && "${MULTIFX_OTA_LOGGED:-0}" != "1" ]]; then
  LOG_DIR="$REPO_ROOT/logs/deploy_ota"
  mkdir -p "$LOG_DIR"
  LOG_TS="$(date '+%Y%m%d_%H%M%S')"
  LOG_FILE="$LOG_DIR/deploy_ota_${LOG_TS}.log"
  LATEST_LOG="$LOG_DIR/latest.log"
  ln -sf "$(basename "$LOG_FILE")" "$LATEST_LOG"
  set +e
  MULTIFX_OTA_LOGGED=1 "$0" ${ORIG_ARGS[@]+"${ORIG_ARGS[@]}"} 2>&1 | tee "$LOG_FILE"
  PIPE_RC=${PIPESTATUS[0]}
  set -e
  echo "[LOG] Saved: $LOG_FILE (latest: $LATEST_LOG)"
  exit "$PIPE_RC"
fi

FW_VER="$(tr -d "[:space:]" < "$REPO_ROOT/VERSION.txt" 2>/dev/null || echo "1.0.0")"
BIN_PATH="$REPO_ROOT/.pio/build/$ENV_NAME/firmware.bin"

if [[ $SKIP_BUILD -eq 0 ]]; then
  command -v pio >/dev/null 2>&1 || { echo "[ERROR] PlatformIO CLI (pio) not found in PATH." >&2; exit 1; }
  echo "[1/4] Building MultiFX v${FW_VER} ($ENV_NAME)..."
  (cd "$REPO_ROOT" && pio run -e "$ENV_NAME")
fi

[[ -f "$BIN_PATH" ]] || { echo "[ERROR] Missing firmware binary: $BIN_PATH" >&2; exit 1; }
BIN_SIZE="$(wc -c < "$BIN_PATH" | tr -d "[:space:]")"
if (( BIN_SIZE > MAX_APP_BYTES )); then
  echo "[ERROR] firmware.bin ($BIN_SIZE bytes) exceeds 4 MB app0/app1 partition limit ($MAX_APP_BYTES bytes)!" >&2
  exit 1
fi
echo "[2/4] Verified firmware.bin size: ${BIN_SIZE} / ${MAX_APP_BYTES} bytes (v${FW_VER})"

if [[ -z "$VOLUME_PATH" ]]; then
  for cand in /Volumes/MULTIFX /Volumes/MultiFX /Volumes/NO\ NAME; do
    if [[ -d "$cand" ]]; then
      VOLUME_PATH="$cand"
      break
    fi
  done
fi

if [[ -z "$VOLUME_PATH" || ! -d "$VOLUME_PATH" ]]; then
  echo "[WARN] MultiFX USB-MSC volume not mounted under /Volumes."
  echo "       Connect the LilyGO T-Display-S3 via USB-C and re-run with --volume /Volumes/<NAME>."
  exit 1
fi

echo "[3/4] Staging firmware.bin -> $VOLUME_PATH/firmware.bin (preserving NVS)..."
cp -f "$BIN_PATH" "$VOLUME_PATH/firmware.bin"
sync

if [[ $NO_EJECT -eq 0 ]] && command -v diskutil >/dev/null 2>&1; then
  echo "[4/4] Ejecting $VOLUME_PATH to trigger clean OTA reboot..."
  diskutil eject "$VOLUME_PATH"
else
  echo "[4/4] Staged $VOLUME_PATH/firmware.bin (skipped eject)."
fi
