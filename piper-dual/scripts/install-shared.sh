#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
single_root="${1:-/home/agilex/piper}"
test -f "$single_root/web/app.js"
test -f "$single_root/collection/service.py"
python3 - "$single_root" "$PWD" <<'PY'
from pathlib import Path
import os,shlex,sys,tempfile,shutil
single,dual=(Path(value).resolve() for value in sys.argv[1:])
def install(path,data):
    if path.exists() and path.read_bytes()==data:return
    with tempfile.NamedTemporaryFile(dir=path.parent,delete=False) as tmp:
        tmp.write(data)
    os.chmod(tmp.name, path.stat().st_mode & 0o777 if path.exists() else 0o644)
    os.replace(tmp.name,path)
def preserve(path):
    backup=path.with_name(path.name+'.before-dual')
    if not backup.exists():shutil.copy2(path,backup)
page=single/'web/single_pick.html'
launcher=single/'scripts/start.sh'
managed=b'# shared-station' in launcher.read_bytes().splitlines()
backup=launcher.with_name('start.sh.before-dual')
if managed and not backup.is_file():
    raise SystemExit('找不到原单臂启动脚本 scripts/start.sh.before-dual，请先恢复该文件')
before=page.read_bytes()
if b'shared-station.js' not in before:
    import hashlib
    if hashlib.sha256(before).hexdigest()!='319be4c0b50a5e6f715d71605a3bf6584405564e8d7709e5a9b376c2f0c2c636':
        raise SystemExit('单臂网页已有其他更改，请合并模式选择器后安装')
    preserve(page)
for name in ('dual-input.js','dual-app.js','shared-station.js'):
    install(single/'web'/name,(dual/'web'/name).read_bytes())
install(page,(dual/'web/single_pick.html').read_bytes())
if not managed:
    preserve(launcher)
wrapper="""#!/usr/bin/env bash
# shared-station
set -euo pipefail
if [[ $# -gt 0 ]]; then exec bash "$(dirname "$0")/start.sh.before-dual" "$@"; fi
export PIPER_SINGLE_ROOT=%s
export PIPER_START_TASK=single
exec bash %s
"""%(shlex.quote(str(single)),shlex.quote(str(dual/'scripts/start.sh')))
install(launcher,wrapper.encode())
PY
