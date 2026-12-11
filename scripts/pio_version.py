# PlatformIO pre-build script: reads VERSION.txt and injects -D FW_VERSION into BUILD_FLAGS.
from pathlib import Path
import re

Import('env')

project_dir = Path(env['PROJECT_DIR'])
ver_file = project_dir / 'VERSION.txt'
raw_ver = ver_file.read_text(encoding='utf-8').strip() if ver_file.exists() else '1.0.0'
m = re.match(r'^v?(\d+\.\d+\.\d+)$', raw_ver)
fw_ver = m.group(1) if m else '1.0.0'

env.Append(CPPDEFINES=[('FW_VERSION', f'\\"{fw_ver}\\"')])
print(f'[MultiFX] Building firmware version: v{fw_ver}')
