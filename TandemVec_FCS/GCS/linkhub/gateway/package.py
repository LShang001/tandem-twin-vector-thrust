"""@file package.py @module LinkHub/ARM64 网关发行
@brief 开发机打包指定固件 SIL、动力学和天枢资源，拒绝包含配置和飞行记录。
@details 依赖开发机已生成的 Linux ARM64 文件，设备只需解包安装。
@frame N/A @units B @ref LinkHub README
"""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import tarfile
import io


def build(root, output):
    gcs = Path('TandemVec_FCS/GCS')
    hub = gcs/'linkhub'
    spec = importlib.util.spec_from_file_location('linkhub_release', root/'tools/linkhub_release.py')
    release = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(release)
    stamp = release.build_stamp(root, kind='release', allow_dirty=True)
    manifest = []
    with tarfile.open(output,'x:gz',compresslevel=3) as tar:
        def add(source, destination=None, executable=False, elf=False):
            if isinstance(source, bytes):
                data=source
            else:
                path=root/source
                if path.resolve()!=path or not path.is_file():
                    raise ValueError(f'找不到发行文件 {source}')
                data=path.read_bytes()
            if elf and (data[:6]!=b'\x7fELF\x02\x01' or data[18:20]!=b'\xb7\x00'):
                raise ValueError(f'需要 Linux ARM64 二进制 {source}')
            name=Path(destination or source).as_posix()
            info=tarfile.TarInfo('LinkHub-ARM64/'+name)
            if name.endswith('.py'):
                compile(data,name,'exec')
            if name=='linkhub-ctl':
                data=data.replace(b'\r\n',b'\n')
            info.mode=0o755 if executable else 0o644
            info.size=len(data)
            tar.addfile(info,io.BytesIO(data))
            manifest.append(hashlib.sha256(data).hexdigest()+'  '+name+'\n')

        for folder in (hub, gcs/'server', hub/'assistant'):
            for path in sorted((root/folder).glob('*.py')):
                add(path.relative_to(root))
        for folder in (hub/'web',hub/'plugins/hello',gcs/'web/vendor/three-r170',Path('simulations/vector-thrust-lab/src/core')):
            for path in sorted((root/folder).rglob('*')):
                if path.is_file() and '__pycache__' not in path.parts and path.suffix not in ('.log','.pyc'):
                    add(path.relative_to(root))
        for name in ('minsnap_planner','mpc_tracker'):
            add(Path('TandemVec_FCS/test_host/fw_sil')/(name+'.py'))
        for name in ('pilot_bench','mission_bench'):
            add(Path('tools/hil')/(name+'.py'))
        for name in ('worker.mjs','worker.mjs.LEGAL.txt','dependencies.txt'):
            add(hub/'pi/bundle'/name)
        for model,prog in [('tandem','fw_real'),('coaxial','fw_coax'),('edf','fw_sedf')]:
            add(Path('tmp/linkhub-sil')/model/prog, hub/'sil_bin'/prog, True, True)
        add(b'linux-aarch64\n',hub/'sil_bin/arm64-release')
        add(Path('tmp/linkhub-sil/coaxial_plant.so'),elf=True)
        add(hub/'gateway/linkhub-ctl','linkhub-ctl',True)
        add(hub/'gateway/gateway-requirements.txt','gateway-requirements.txt')
        add(hub/'gateway/README.md','README.md')
        add((json.dumps(stamp, ensure_ascii=False, indent=2) + '\n').encode('utf-8'),'build_info.json')
        add(''.join(manifest).encode(),'MANIFEST.sha256')
    print(output,len(manifest),hashlib.sha256(output.read_bytes()).hexdigest())


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    build(args.root.resolve(),args.output)
