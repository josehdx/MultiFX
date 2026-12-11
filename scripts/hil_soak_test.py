#!/usr/bin/env python3
# Layer 4: Hardware-in-the-Loop (HIL) USB-MIDI Soak & Serial Telemetry Validator for MultiFX.
# Parses 1s telemetry blocks from SerialMonitor.h and asserts zero audioUnderflows, partialRx,
# phaseTears, rx/tx errors, or Core 0 DSP deadline overruns (>160,000 cycles @ 96 kHz / 64 frames).

import argparse
import re
import sys
import time

MAX_DSP_CYCLES_96K = 160000

METRIC_PATTERNS = {
    'dsp_load': re.compile(r'DSP Core 0 Load\s*:\s*(\d+)%'),
    'ctrl_load': re.compile(r'Ctrl Core 1 Load\s*:\s*(\d+)%'),
    'free_sram_kb': re.compile(r'Internal SRAM\s*:\s*(\d+)K'),
    'free_psram_kb': re.compile(r'External PSRAM\s*:\s*(\d+)K'),
    'sample_rate': re.compile(r'Sample Rate\s*:\s*(\d+)\s*Hz'),
    'underflows': re.compile(r'Audio Underflows\s*:\s*(\d+)'),
    'peak_loop_ms': re.compile(r'Peak Loop Latency\s*:\s*(\d+)\s*ms'),
    'peak_dsp_cyc': re.compile(r'Peak DSP Loop Cyc\s*:\s*(\d+)'),
    'partial_rx': re.compile(r'Partial RX Reads\s*:\s*(\d+)'),
    'phase_tears': re.compile(r'Word Phase Tears\s*:\s*(\d+)'),
    'rx_errors': re.compile(r'RX Driver Errors\s*:\s*(\d+)'),
    'tx_errors': re.compile(r'TX Driver Errors\s*:\s*(\d+)'),
}


def parse_telemetry_text(text: str) -> dict[str, int]:
    metrics: dict[str, int] = {}
    for key, pat in METRIC_PATTERNS.items():
        matches = pat.findall(text)
        if matches:
            metrics[key] = max(int(m) for m in matches)
    return metrics


def evaluate_telemetry(metrics: dict[str, int], max_dsp_cyc: int = MAX_DSP_CYCLES_96K) -> list[str]:
    failures: list[str] = []
    for zero_key, label in [
        ('underflows', 'Audio Underflows'),
        ('partial_rx', 'Partial RX Reads'),
        ('phase_tears', 'Word Phase Tears'),
        ('rx_errors', 'RX Driver Errors'),
        ('tx_errors', 'TX Driver Errors'),
    ]:
        val = metrics.get(zero_key, 0)
        if val > 0:
            failures.append(f'{label} = {val} (expected 0)')
    dsp_cyc = metrics.get('peak_dsp_cyc', 0)
    if dsp_cyc > max_dsp_cyc:
        failures.append(f'Peak DSP Loop Cyc = {dsp_cyc} > budget {max_dsp_cyc}')
    return failures


def run_self_test() -> int:
    healthy_sample = (
        'DSP Core 0 Load  : 38%\n'
        'Ctrl Core 1 Load : 12%\n'
        'Internal SRAM    : 142K Free\n'
        'External PSRAM   : 7680K Free\n'
        'Sample Rate      : 96000 Hz\n'
        'Audio Underflows : 0\n'
        'Peak Loop Latency: 6 ms\n'
        'Peak DSP Loop Cyc: 94210\n'
        'Partial RX Reads : 0\n'
        'Word Phase Tears : 0\n'
        'RX Driver Errors : 0\n'
        'TX Driver Errors : 0\n'
    )
    m_ok = parse_telemetry_text(healthy_sample)
    assert m_ok['sample_rate'] == 96000 and m_ok['peak_dsp_cyc'] == 94210
    assert evaluate_telemetry(m_ok) == []

    bad_sample = healthy_sample.replace('Audio Underflows : 0', 'Audio Underflows : 2').replace('94210', '175000')
    errs = evaluate_telemetry(parse_telemetry_text(bad_sample))
    assert len(errs) == 2, f'Expected 2 failures, got {errs}'
    print('[PASS] scripts/hil_soak_test.py telemetry parser self-test passed')
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description='USB-MIDI HIL Soak & Serial Telemetry Validator for MultiFX.')
    ap.add_argument('--port', default='', help='Serial port (e.g. /dev/cu.usbmodem1101)')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--midi-port', default='TTGO', help='Substring of USB-MIDI output port name')
    ap.add_argument('--duration', type=int, default=60, help='Soak duration in seconds')
    ap.add_argument('--max-dsp-cyc', type=int, default=MAX_DSP_CYCLES_96K)
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args()

    if args.self_test:
        return run_self_test()

    try:
        import serial  # type: ignore
    except ImportError:
        print('[ERROR] pyserial not installed. Install with: pip install pyserial mido python-rtmidi', file=sys.stderr)
        return 1

    if not args.port:
        print('[ERROR] Pass --port /dev/cu.usbmodem1101 (or run --self-test offline).', file=sys.stderr)
        return 2

    midi_out = None
    try:
        import mido  # type: ignore
        for name in mido.get_output_names():
            if args.midi_port.lower() in name.lower():
                midi_out = mido.open_output(name)
                print(f'[MIDI] Connected to {name}')
                break
    except Exception as exc:
        print(f'[WARN] MIDI backend unavailable ({exc}); monitoring serial telemetry only.')

    captured: list[str] = []
    deadline = time.monotonic() + args.duration
    step = 0
    with serial.Serial(args.port, args.baud, timeout=0.25) as ser:
        while time.monotonic() < deadline:
            line = ser.readline().decode('utf-8', errors='replace')
            if line:
                captured.append(line)
            if midi_out is not None:
                cc_val = (step * 17) % 128
                midi_out.send(mido.Message('control_change', control=11, value=cc_val))
                if step % 25 == 0:
                    midi_out.send(mido.Message('control_change', control=1, value=127))
                if step % 100 == 0:
                    midi_out.send(mido.Message('control_change', control=2, value=127))
            step += 1

    if midi_out is not None:
        midi_out.close()

    metrics = parse_telemetry_text(''.join(captured))
    print('[SUMMARY]', metrics)
    failures = evaluate_telemetry(metrics, max_dsp_cyc=args.max_dsp_cyc)
    if failures:
        for f in failures:
            print(f'[FAIL] {f}', file=sys.stderr)
        return 1
    print('[PASS] HIL soak test completed with zero faults.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
