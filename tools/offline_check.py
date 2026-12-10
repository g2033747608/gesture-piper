"""Run regression checks without CAN access or hardware motion."""
import os,subprocess,sys
from pathlib import Path

def main():
    root=Path(__file__).resolve().parents[1]
    temp=root/'.local/tmp';temp.mkdir(parents=True,exist_ok=True)
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',TEMP=str(temp),TMP=str(temp),TMPDIR=str(temp))
    commands=[[sys.executable,'-B','-m','unittest','discover','-s','tests','-v'],
              ['node','--test',*[str(p.relative_to(root)) for p in (root/'tests').glob('*.test.mjs')]]]
    for command in commands:
        code=subprocess.call(command,cwd=str(root),env=env)
        if code:return code
    return 0

if __name__=='__main__':raise SystemExit(main())
