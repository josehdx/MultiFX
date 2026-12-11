#!/usr/bin/env python3
# Automatic VERSION.txt bumper & companion-file synchronizer for MultiFX.
# Keeps VERSION.txt, CHANGELOG.md, and README.md synchronized and powers .githooks/pre-commit.

import argparse
import datetime
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

SEMVER_RE = re.compile(r'^v?(\d+)\.(\d+)\.(\d+)$')


def normalize_semver(raw: str) -> str:
    m = SEMVER_RE.match(raw.strip())
    if not m:
        raise ValueError(f'Expected SemVer X.Y.Z in VERSION.txt, got: {raw!r}')
    return f'{int(m.group(1))}.{int(m.group(2))}.{int(m.group(3))}'


def compute_next_version(current: str, mode: str) -> str:
    norm = normalize_semver(current)
    major, minor, patch = (int(x) for x in norm.split('.'))
    if mode == 'major':
        return f'{major + 1}.0.0'
    if mode == 'minor':
        return f'{major}.{minor + 1}.0'
    return f'{major}.{minor}.{patch + 1}'


def sync_repo_version(
    root: Path,
    target_ver: str,
    note: str = '',
    dry_run: bool = False,
    today: str = '',
) -> list[str]:
    target_ver = normalize_semver(target_ver)
    date_str = today or datetime.date.today().isoformat()
    bullet = note.strip() or 'Automated firmware release version sync across project metadata.'
    updates: list[tuple[Path, str]] = []

    ver_p = root / 'VERSION.txt'
    cur_raw = ver_p.read_text(encoding='utf-8') if ver_p.exists() else ''
    if cur_raw != f'{target_ver}\n':
        updates.append((ver_p, f'{target_ver}\n'))

    chg_p = root / 'CHANGELOG.md'
    if chg_p.exists():
        chg_old = chg_p.read_text(encoding='utf-8')
        if f'## [{target_ver}]' not in chg_old:
            entry = (
                f'## [{target_ver}] — {date_str}\n'
                f'### Changed\n'
                f'- {bullet}\n'
            )
            lines = chg_old.splitlines(keepends=True)
            if lines and lines[0].startswith('# '):
                rest = ''.join(lines[1:]).lstrip('\n')
                chg_new = f'{lines[0]}\n{entry}\n{rest}'
            else:
                chg_new = f'{entry}\n{chg_old}'
            updates.append((chg_p, chg_new))

    readme_p = root / 'README.md'
    if readme_p.exists():
        rm_old = readme_p.read_text(encoding='utf-8')
        rm_new = re.sub(
            r'(Canonical SemVer string \(`)\d+\.\d+\.\d+(`)',
            lambda m: f'{m.group(1)}{target_ver}{m.group(2)}',
            rm_old,
            count=1,
        )
        if rm_new != rm_old:
            updates.append((readme_p, rm_new))

    touched = [p.relative_to(root).as_posix() for p, _ in updates]
    if not dry_run:
        for p, content in updates:
            p.write_text(content, encoding='utf-8')
    return touched


def verify_sync(root: Path) -> None:
    ver_p = root / 'VERSION.txt'
    if not ver_p.exists():
        raise AssertionError('Missing VERSION.txt')
    ver = normalize_semver(ver_p.read_text(encoding='utf-8'))
    chg_p = root / 'CHANGELOG.md'
    if chg_p.exists():
        chg = chg_p.read_text(encoding='utf-8')
        if f'## [{ver}]' not in chg:
            raise AssertionError(f'CHANGELOG.md missing section ## [{ver}]')
    readme_p = root / 'README.md'
    if readme_p.exists():
        rm = readme_p.read_text(encoding='utf-8')
        if 'Canonical SemVer string (`' in rm and f'Canonical SemVer string (`{ver}`' not in rm:
            raise AssertionError(f'README.md version stamp out of sync with VERSION.txt ({ver})')


def git_head_version(root: Path) -> str:
    res = subprocess.run(
        ['git', '-C', str(root), 'show', 'HEAD:VERSION.txt'],
        capture_output=True,
        text=True,
    )
    if res.returncode == 0 and res.stdout.strip():
        return normalize_semver(res.stdout)
    return ''


def run_pre_commit(root: Path) -> int:
    if os.environ.get('SKIP_VERSION_BUMP', '0') == '1':
        print('[INFO] SKIP_VERSION_BUMP=1 — skipping automatic version bump.')
        return 0
    if not shutil.which('git') or not (root / '.git').exists():
        return 0
    staged_res = subprocess.run(
        ['git', '-C', str(root), 'diff', '--cached', '--name-only'],
        capture_output=True,
        text=True,
        check=True,
    )
    staged = [ln.strip() for ln in staged_res.stdout.splitlines() if ln.strip()]
    if not staged:
        return 0

    cur_ver = normalize_semver((root / 'VERSION.txt').read_text(encoding='utf-8'))
    head_ver = git_head_version(root)
    meta_files = {'VERSION.txt', 'CHANGELOG.md', 'README.md'}
    non_meta = [f for f in staged if f not in meta_files]
    shown = ', '.join(f'`{f}`' for f in (non_meta or staged)[:6])
    extra = f' (+{len(non_meta) - 6} more)' if len(non_meta) > 6 else ''
    auto_note = f'Automated pre-commit firmware bump covering {shown}{extra}.'

    if head_ver and cur_ver == head_ver:
        target_ver = compute_next_version(cur_ver, 'patch')
        touched = sync_repo_version(root, target_ver, note=auto_note)
        action_label = f'{cur_ver} -> {target_ver}'
    else:
        target_ver = cur_ver
        touched = sync_repo_version(root, target_ver, note=auto_note)
        action_label = f'{target_ver} (manual version preserved, synced companion files)'

    if touched:
        subprocess.run(['git', '-C', str(root), 'add', '--', *touched], check=True)
        print(f'[AUTO-VERSION] {action_label} | staged: {", ".join(touched)}')
    return 0


def install_hook(root: Path) -> None:
    hook_p = root / '.githooks' / 'pre-commit'
    if not hook_p.exists():
        raise FileNotFoundError(f'Missing hook file: {hook_p}')
    hook_p.chmod(0o755)
    if shutil.which('git') and (root / '.git').exists():
        subprocess.run(['git', '-C', str(root), 'config', 'core.hooksPath', '.githooks'], check=True)
        print('[OK] Activated Git pre-commit hook (core.hooksPath = .githooks)')
    else:
        print('[INFO] Marked .githooks/pre-commit executable (git repo not detected yet)')


def run_self_test() -> int:
    assert normalize_semver('v1.0.0') == '1.0.0'
    assert compute_next_version('1.0.0', 'patch') == '1.0.1'
    assert compute_next_version('1.0.9', 'minor') == '1.1.0'
    assert compute_next_version('1.9.9', 'major') == '2.0.0'
    with tempfile.TemporaryDirectory(prefix='mfx_bump_selftest_') as tmp:
        troot = Path(tmp)
        (troot / 'VERSION.txt').write_text('1.0.0\n', encoding='utf-8')
        (troot / 'CHANGELOG.md').write_text(
            '# MultiFX Firmware — Changelog\n\n## [1.0.0] — 2026-12-11\n### Added\n- Init.\n',
            encoding='utf-8',
        )
        (troot / 'README.md').write_text(
            'Canonical SemVer string (`1.0.0`)\n',
            encoding='utf-8',
        )
        touched = sync_repo_version(troot, '1.0.1', note='Self-test bump.', today='2026-12-11')
        assert set(touched) == {'VERSION.txt', 'CHANGELOG.md', 'README.md'}
        verify_sync(troot)
        assert 'Canonical SemVer string (`1.0.1`)' in (troot / 'README.md').read_text(encoding='utf-8')
        assert sync_repo_version(troot, '1.0.1', note='Idempotent.') == []
    print('[PASS] scripts/bump_version.py self-test passed')
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description='Bump or sync MultiFX firmware VERSION.txt and companion files.')
    ap.add_argument('--root', default=str(Path(__file__).resolve().parent.parent))
    grp = ap.add_mutually_exclusive_group()
    grp.add_argument('--patch', action='store_true', help='Increment patch version X.Y.Z -> X.Y.(Z+1) (default)')
    grp.add_argument('--minor', action='store_true', help='Increment minor version X.Y.Z -> X.(Y+1).0')
    grp.add_argument('--major', action='store_true', help='Increment major version X.Y.Z -> (X+1).0.0')
    grp.add_argument('--set', dest='set_ver', metavar='X.Y.Z', help='Set explicit SemVer (e.g. 1.1.0 or 2.0.0)')
    grp.add_argument('--sync-only', action='store_true', help='Sync companion files to current VERSION.txt')
    grp.add_argument('--pre-commit', action='store_true', help='Run automatic Git pre-commit hook logic')
    grp.add_argument('--verify-sync', action='store_true', help='Verify VERSION.txt matches companion files')
    grp.add_argument('--install-hook', action='store_true', help='Configure git core.hooksPath to .githooks')
    grp.add_argument('--self-test', action='store_true', help='Run isolated sandbox unit tests')
    ap.add_argument('--note', default='', help='Custom CHANGELOG.md bullet note')
    ap.add_argument('--dry-run', action='store_true', help='Preview changes without writing files')
    args = ap.parse_args()

    if args.self_test:
        return run_self_test()
    root = Path(args.root).resolve()
    if args.install_hook:
        install_hook(root)
        return 0
    if args.verify_sync:
        verify_sync(root)
        print(f'[OK] VERSION.txt ({(root / "VERSION.txt").read_text(encoding="utf-8").strip()}) is synced.')
        return 0
    if args.pre_commit:
        return run_pre_commit(root)

    cur_ver = normalize_semver((root / 'VERSION.txt').read_text(encoding='utf-8'))
    if args.sync_only:
        target = cur_ver
    elif args.set_ver:
        target = normalize_semver(args.set_ver)
    elif args.major:
        target = compute_next_version(cur_ver, 'major')
    elif args.minor:
        target = compute_next_version(cur_ver, 'minor')
    else:
        target = compute_next_version(cur_ver, 'patch')

    touched = sync_repo_version(root, target, note=args.note, dry_run=args.dry_run)
    prefix = '[DRY-RUN]' if args.dry_run else '[BUMPED]'
    print(f'{prefix} {cur_ver} -> {target} | files: {", ".join(touched) if touched else "already synced"}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
