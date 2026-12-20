"""Build a portable distribution from an unmodified Python embeddable zip and wheels."""
import hashlib
import sys
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
from tempfile import TemporaryDirectory
import shutil

src = Path(__file__).resolve().parent
cache = Path(sys.argv[1])
out = Path(sys.argv[2])
with TemporaryDirectory() as work:
    root = Path(work)/'FactoryV2'
    runtime = root/'runtime'
    packages = runtime/'Lib'/'site-packages'
    for line in (src/'windows.sha256').read_text().splitlines():
        sha,name = line.split()
        path = cache/name
        if hashlib.sha256(path.read_bytes()).hexdigest()!=sha:
            raise ValueError('Unexpected distribution: '+name)
        with ZipFile(path) as archive:
            archive.extractall(runtime if name=='python.zip' else packages)
    (runtime/'python313._pth').write_text('python313.zip\n.\nLib\\site-packages\n..\nimport site\n',encoding='ascii')
    for folder in ['warehouse','tests','tools']:
        shutil.copytree(src/folder,root/folder,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
    for filename in ['main.py','README.md','requirements.txt','一键接入比赛.cmd']:
        shutil.copy2(src/filename,root/filename)
    with ZipFile(out,'w',ZIP_DEFLATED,compresslevel=4) as z:
        for file in sorted(root.rglob('*')):
            if file.is_file():
                z.write(file,file.relative_to(work))
    print(out, out.stat().st_size)
