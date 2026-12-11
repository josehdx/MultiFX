#!/usr/bin/env python3
# Layer 5: KiCad-to-Firmware Pinout & Hardware Reference Verifier for MultiFX (TARGET_LILYGO).
# Cross-checks BoardHAL.h, PowerManager.h, include/tft_setup.h, HARDWARE_REF.md, and optional .kicad_pcb.

import argparse
from pathlib import Path
import re
import sys

EXPECTED_I2S = {'mclk': 43, 'bclk': 44, 'ws': 18, 'dout': 21, 'din': 17}
EXPECTED_TFT = {'TFT_CS': 6, 'TFT_DC': 7, 'TFT_RST': 5, 'TFT_WR': 8, 'TFT_RD': 9, 'TFT_BL': 38}
EXPECTED_ADC1 = {'pb1': 1, 'pb2': 2, 'par1': 3, 'pb3': 10, 'bat': 4}
RESERVED_FLASH_PSRAM_GPIOS = set(range(26, 38))


def check_kicad_pcb(pcb_path: Path) -> list[str]:
    errors: list[str] = []
    raw = pcb_path.read_text(encoding='utf-8', errors='replace')
    expected_nets = {
        '/ESP32/17', '/ESP32/18{slash}WS', '/ESP32/21', '/ESP32/43', '/ESP32/44',
        '/ESP32/PB1', '/ESP32/PB2', '/ESP32/PB3', '/ESP32/PK1',
    }
    for net in sorted(expected_nets):
        if net not in raw:
            errors.append(f'KiCad PCB {pcb_path.name} missing expected net {net}')
    return errors


def verify_repo_pinmap(root: Path, kicad_pcb: str = '') -> list[str]:
    errors: list[str] = []

    board_hal = (root / 'src/hardware/BoardHAL.h').read_text(encoding='utf-8')
    power_mgr = (root / 'src/hardware/PowerManager.h').read_text(encoding='utf-8')
    tft_setup = (root / 'include/tft_setup.h').read_text(encoding='utf-8')
    hw_ref = (root / 'HARDWARE_REF.md').read_text(encoding='utf-8')

    # 1. Verify Mode 0 I2S pins in BoardHAL.h and PowerManager.h
    for sig, gpio in EXPECTED_I2S.items():
        if not re.search(rf'\.{sig}\s*=\s*\(gpio_num_t\){gpio}\b', board_hal):
            errors.append(f'BoardHAL.h mismatch for I2S .{sig} (expected GPIO {gpio})')
        if not re.search(rf'\.{sig}\s*=\s*GPIO_NUM_{gpio}\b', power_mgr):
            errors.append(f'PowerManager.h mismatch for I2S .{sig} (expected GPIO_NUM_{gpio})')

    # 2. Verify ST7789 8-bit parallel pins & backlight GPIO 38 in include/tft_setup.h
    for macro, gpio in EXPECTED_TFT.items():
        if not re.search(rf'^\s*#define\s+{macro}\s+{gpio}\b', tft_setup, re.M):
            errors.append(f'include/tft_setup.h missing #define {macro} {gpio}')

    # 3. Verify ADC1 pedal/pot/battery pins in BoardHAL.h
    if 'pb1 = analogRead(1)' not in board_hal or 'pb2 = analogRead(2)' not in board_hal:
        errors.append('BoardHAL.h missing pb1=GPIO 1 / pb2=GPIO 2 analogRead mapping')
    if 'par1 = analogRead(3)' not in board_hal or 'pb3  = analogRead(10)' not in board_hal:
        errors.append('BoardHAL.h missing par1=GPIO 3 / pb3=GPIO 10 analogRead mapping')
    if 'bat.store(analogRead(4)' not in board_hal:
        errors.append('BoardHAL.h missing bat=GPIO 4 analogRead mapping')

    # 4. Ensure no reserved Flash/Octal-PSRAM GPIO 26..37 appears in active TARGET_LILYGO pin assignments
    lilygo_section = board_hal.split('#else')[0]
    for bad_gpio in sorted(RESERVED_FLASH_PSRAM_GPIOS):
        if re.search(rf'(?:gpio_num_t\)|GPIO_NUM_|analogRead\(|digitalWrite\(|pinMode\()\s*{bad_gpio}\b', lilygo_section):
            errors.append(f'Reserved Flash/PSRAM GPIO {bad_gpio} referenced in TARGET_LILYGO BoardHAL.h')

    # 5. Cross-check HARDWARE_REF.md table consistency
    for gpio in list(EXPECTED_I2S.values()) + list(EXPECTED_ADC1.values()) + [38]:
        if f'**{gpio}**' not in hw_ref:
            errors.append(f'HARDWARE_REF.md missing pin entry **{gpio}**')

    if kicad_pcb:
        pcb_p = Path(kicad_pcb)
        if not pcb_p.exists():
            errors.append(f'KiCad PCB file not found: {pcb_p}')
        else:
            errors.extend(check_kicad_pcb(pcb_p))

    return errors


def main() -> int:
    ap = argparse.ArgumentParser(description='Verify MultiFX firmware GPIO/I2S/TFT/ADC pinout against hardware spec.')
    ap.add_argument('--root', default=str(Path(__file__).resolve().parent.parent))
    ap.add_argument('--kicad-pcb', default='', help='Optional path to audiofx.kicad_pcb for netlist check')
    args = ap.parse_args()

    errs = verify_repo_pinmap(Path(args.root).resolve(), args.kicad_pcb)
    if errs:
        for e in errs:
            print(f'[FAIL] {e}', file=sys.stderr)
        return 1
    print('[PASS] KiCad/Hardware pinout verified across BoardHAL.h, PowerManager.h, tft_setup.h, & HARDWARE_REF.md')
    return 0


if __name__ == '__main__':
    sys.exit(main())
