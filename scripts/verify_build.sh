#!/usr/bin/env bash
set -euo pipefail
export PATH="$HOME/.platformio/penv/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"

# Layer 2: Zero-Hardware Firmware Build, Version Sync, Host Test & Static Analysis Gate
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ENV_NAME="lilygo-t-display-s3"
MAX_APP_BYTES=4194304
QUICK_ONLY=0
NO_LOG=0
ORIG_ARGS=("$@")

while [[ $# -gt 0 ]]; do
  case "$1" in
    --quick)  QUICK_ONLY=1; shift ;;
    --no-log) NO_LOG=1; shift ;;
    -h|--help)
      echo "Usage: $0 [--quick] [--no-log]"
      exit 0 ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2; exit 2 ;;
  esac
done

if [[ $NO_LOG -eq 0 && "${MULTIFX_VERIFY_LOGGED:-0}" != "1" ]]; then
  LOG_DIR="$REPO_ROOT/logs/verify_build"
  mkdir -p "$LOG_DIR"
  LOG_TS="$(date '+%Y%m%d_%H%M%S')"
  LOG_FILE="$LOG_DIR/verify_build_${LOG_TS}.log"
  LATEST_LOG="$LOG_DIR/latest.log"
  ln -sf "$(basename "$LOG_FILE")" "$LATEST_LOG"
  set +e
  MULTIFX_VERIFY_LOGGED=1 "$0" ${ORIG_ARGS[@]+"${ORIG_ARGS[@]}"} 2>&1 | tee "$LOG_FILE"
  PIPE_RC=${PIPESTATUS[0]}
  set -e
  echo "[LOG] Saved: $LOG_FILE (latest: $LATEST_LOG)"
  exit "$PIPE_RC"
fi

echo "============================================================"
echo "[MultiFX Build & Static Verification Gate]"
echo "============================================================"

# 1. Version sync, script syntax, & KiCad pinmap verification (0 hardware required)
python3 "$REPO_ROOT/scripts/bump_version.py" --verify-sync
python3 "$REPO_ROOT/scripts/bump_version.py" --self-test
python3 "$REPO_ROOT/scripts/verify_kicad_pinmap.py" --root "$REPO_ROOT"
python3 "$REPO_ROOT/scripts/hil_soak_test.py" --self-test
for py_f in "$REPO_ROOT"/scripts/*.py; do
  [ -f "$py_f" ] && python3 -m py_compile "$py_f"
done
for sh_f in "$REPO_ROOT"/scripts/*.sh "$REPO_ROOT"/.githooks/pre-commit; do
  [ -f "$sh_f" ] && bash -n "$sh_f"
done
echo "[PASS] Version sync, Python/Bash syntax, KiCad pinmap, & HIL parser self-tests clean."

# 2. Host-native C++ DSP/MIDI unit tests (clang++ fallback if pio is unavailable)
if command -v clang++ >/dev/null 2>&1 && [[ -f "$REPO_ROOT/test/test_native/test_main.cpp" ]]; then
  TMP_TEST_BIN="$(mktemp /tmp/multifx_native_test.XXXXXX)"
  trap 'rm -f "$TMP_TEST_BIN"' EXIT
  clang++ -std=c++17 -O2 -Wall -Wextra "$REPO_ROOT/test/test_native/test_main.cpp" -o "$TMP_TEST_BIN"
  "$TMP_TEST_BIN"
fi

if [[ $QUICK_ONLY -eq 1 ]]; then
  echo "[OK] Quick verification gate passed (--quick)."
  exit 0
fi

# 3. PlatformIO firmware compile, partition size check, & compile_commands.json
if command -v pio >/dev/null 2>&1; then
  (cd "$REPO_ROOT" && pio run -e "$ENV_NAME")
  BIN_PATH="$REPO_ROOT/.pio/build/$ENV_NAME/firmware.bin"
  if [[ -f "$BIN_PATH" ]]; then
    BIN_SIZE="$(wc -c < "$BIN_PATH" | tr -d "[:space:]")"
    if (( BIN_SIZE > MAX_APP_BYTES )); then
      echo "[ERROR] firmware.bin ($BIN_SIZE B) exceeds 4 MB partition limit ($MAX_APP_BYTES B)!" >&2
      exit 1
    fi
    echo "[PASS] firmware.bin size OK: ${BIN_SIZE} / ${MAX_APP_BYTES} bytes"
  fi
  (cd "$REPO_ROOT" && pio run -e "$ENV_NAME" -t compiledb >/dev/null)
  echo "[PASS] Generated compile_commands.json"
else
  echo "[WARN] pio CLI not found in PATH — skipped ESP32-S3 firmware compile."
fi

# 4. Optional cppcheck static analysis scoped strictly to src/ (excluding vendored lib/esp-dsp)
if command -v cppcheck >/dev/null 2>&1; then
  cppcheck --quiet --error-exitcode=1 --enable=warning,performance,portability \
    --suppress=missingIncludeSystem --suppress="*:*lib/esp-dsp*" \
    -DTARGET_LILYGO -DFW_MODE_HYBRID=1 \
    -I"$REPO_ROOT/include" -I"$REPO_ROOT/src/core" -I"$REPO_ROOT/src/dsp" \
    -I"$REPO_ROOT/src/dsp/effects" -I"$REPO_ROOT/src/hardware" \
    -I"$REPO_ROOT/src/control" -I"$REPO_ROOT/src/system" \
    "$REPO_ROOT/src"
  echo "[PASS] cppcheck static analysis clean."
else
  echo "[INFO] cppcheck not installed — skipped optional C++ static lint."
fi

echo "============================================================"
echo "[OK] MultiFX Verification Gate Passed!"
echo "============================================================"
