#!/usr/bin/env bash
set -euo pipefail
export PATH="$HOME/.platformio/penv/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"

# Layer 4: Read 64 KB coredump partition (0xFF0000 in partitions_16MB.csv) or symbolize backtrace addresses
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ELF_PATH="$REPO_ROOT/.pio/build/lilygo-t-display-s3/firmware.elf"
OUT_DUMP="$REPO_ROOT/logs/coredump_latest.bin"
mkdir -p "$REPO_ROOT/logs"

if [[ $# -ge 1 && "$1" == "--addrs" ]]; then
  shift
  [[ -f "$ELF_PATH" ]] || { echo "[ERROR] Build firmware first so $ELF_PATH exists." >&2; exit 1; }
  ADDR2LINE="$(find "$HOME/.platformio/packages" -name "xtensa-esp32s3-elf-addr2line" 2>/dev/null | head -n 1)"
  [[ -n "$ADDR2LINE" ]] || { echo "[ERROR] xtensa-esp32s3-elf-addr2line not found." >&2; exit 1; }
  "$ADDR2LINE" -pfiaC -e "$ELF_PATH" "$@"
  exit 0
fi

PORT="${1:-}"
if [[ -z "$PORT" ]]; then
  echo "Usage:"
  echo "  $0 /dev/cu.usbmodem1101          # Dump 64 KB coredump partition (0xFF0000) to logs/coredump_latest.bin"
  echo "  $0 --addrs 0x42001234 0x4037abcd  # Symbolize Guru Meditation backtrace PCs against firmware.elf"
  exit 2
fi

ESPTOOL="$(find "$HOME/.platformio/packages" -name "esptool.py" 2>/dev/null | head -n 1)"
[[ -n "$ESPTOOL" ]] || { echo "[ERROR] esptool.py not found under ~/.platformio/packages." >&2; exit 1; }
python3 "$ESPTOOL" --chip esp32s3 --port "$PORT" read_flash 0xFF0000 0x10000 "$OUT_DUMP"
echo "[OK] Saved 64 KB coredump partition to $OUT_DUMP"
