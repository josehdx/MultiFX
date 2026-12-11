#!/usr/bin/env bash
set -euo pipefail
export PATH="$HOME/.platformio/penv/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"

# Layer 1: Direct USB-Serial Upload to LilyGO T-Display-S3 (preserves NVS) with automatic logging
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ENV_NAME="lilygo-t-display-s3"
UPLOAD_PORT=""
RUN_MONITOR=0
NO_LOG=0
ORIG_ARGS=("$@")

while [[ $# -gt 0 ]]; do
  case "$1" in
    --env)     ENV_NAME="${2:?Missing value for --env}"; shift 2 ;;
    --port)    UPLOAD_PORT="${2:?Missing serial device for --port}"; shift 2 ;;
    --monitor) RUN_MONITOR=1; shift ;;
    --no-log)  NO_LOG=1; shift ;;
    -h|--help)
      echo "Usage: $0 [--env lilygo-t-display-s3] [--port /dev/cu.usbmodem1101] [--monitor] [--no-log]"
      exit 0 ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2; exit 2 ;;
  esac
done

if [[ $NO_LOG -eq 0 && "${MULTIFX_UPLOAD_LOGGED:-0}" != "1" ]]; then
  LOG_DIR="$REPO_ROOT/logs/upload"
  mkdir -p "$LOG_DIR"
  LOG_TS="$(date '+%Y%m%d_%H%M%S')"
  LOG_FILE="$LOG_DIR/upload_${LOG_TS}.log"
  LATEST_LOG="$LOG_DIR/latest.log"
  ln -sf "$(basename "$LOG_FILE")" "$LATEST_LOG"
  set +e
  MULTIFX_UPLOAD_LOGGED=1 "$0" ${ORIG_ARGS[@]+"${ORIG_ARGS[@]}"} 2>&1 | tee "$LOG_FILE"
  PIPE_RC=${PIPESTATUS[0]}
  set -e
  echo "[LOG] Saved: $LOG_FILE (latest: $LATEST_LOG)"
  if [[ $PIPE_RC -ne 0 ]]; then
    exit "$PIPE_RC"
  fi
  if [[ $RUN_MONITOR -eq 1 ]]; then
    MON_DIR="$REPO_ROOT/logs/monitor"
    mkdir -p "$MON_DIR"
    MON_TS="$(date '+%Y%m%d_%H%M%S')"
    MON_FILE="$MON_DIR/monitor_${MON_TS}.log"
    MON_LATEST="$MON_DIR/latest.log"
    ln -sf "$(basename "$MON_FILE")" "$MON_LATEST"
    MON_ARGS=(device monitor -e "$ENV_NAME" --filter esp32_exception_decoder)
    [[ -n "$UPLOAD_PORT" ]] && MON_ARGS+=(--port "$UPLOAD_PORT")
    echo "[MONITOR] Logging serial output -> $MON_FILE (latest: $MON_LATEST) — press Ctrl+C to stop"
    set +e
    (cd "$REPO_ROOT" && pio "${MON_ARGS[@]}") 2>&1 | tee "$MON_FILE"
    MON_RC=${PIPESTATUS[0]}
    set -e
    echo "[LOG] Saved monitor log: $MON_FILE (latest: $MON_LATEST)"
    exit "$MON_RC"
  fi
  exit 0
fi

command -v pio >/dev/null 2>&1 || { echo "[ERROR] PlatformIO CLI (pio) not found in PATH." >&2; exit 1; }
FW_VER="$(tr -d "[:space:]" < "$REPO_ROOT/VERSION.txt" 2>/dev/null || echo "1.0.0")"
PIO_ARGS=(run -e "$ENV_NAME" -t upload)
[[ -n "$UPLOAD_PORT" ]] && PIO_ARGS+=(--upload-port "$UPLOAD_PORT")

echo "============================================================"
echo "[MultiFX USB-Serial Upload] v${FW_VER} ($ENV_NAME)"
echo "============================================================"
(cd "$REPO_ROOT" && pio "${PIO_ARGS[@]}")
echo "[OK] Upload complete (v${FW_VER}, NVS preserved)."

if [[ $NO_LOG -eq 1 && $RUN_MONITOR -eq 1 ]]; then
  MON_ARGS=(device monitor -e "$ENV_NAME" --filter esp32_exception_decoder)
  [[ -n "$UPLOAD_PORT" ]] && MON_ARGS+=(--port "$UPLOAD_PORT")
  (cd "$REPO_ROOT" && pio "${MON_ARGS[@]}")
fi
