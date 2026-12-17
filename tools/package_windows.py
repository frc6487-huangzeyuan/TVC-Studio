"""Construct a per-user Windows installer and a separate source archive.
Run on the build machine from the Studio project directory.
"""
import argparse,os,shutil,subprocess,sys,zipfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
VERSION='0.1.2'
BUILD=ROOT/'release-build'/VERSION
CACHED_RUNTIME=ROOT/'release-build'/'stage'/'runtime'
STAGE=BUILD/'stage'
RUNTIME=STAGE/'runtime'
HOME=Path.home()
INNO=Path(os.environ.get('TVC_ISCC',r'C:\Users\huang\Documents\ChatGPT\TVC\release-tools\Inno\ISCC.exe'))
BASE=Path(sys.base_prefix)
ARD=HOME/'AppData/Local/Arduino15'
TAURI_EXE=Path(os.environ.get('TVC_TAURI_EXE',ROOT/'runtime/tauri/TVC Studio Tauri.exe'))
def ignore(_dir,names):
    return {n for n in names if n in {'.git','__pycache__','.venv','node_modules','NetworkSecrets.h','inventory.yaml'} or n.endswith(('.pyc','.pdb','.ilk'))}
def cp(src,dst):
    if not src.exists():raise RuntimeError(f'缺少发行依赖：{src}')
    if src.is_dir():shutil.copytree(src,dst,ignore=ignore,dirs_exist_ok=True)
    else:dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,dst)
def bundle_simulation():
    import hashlib,json
    sys.path.insert(0,str(ROOT))
    from app.compiler import EXTS,build_is_current,current_project
    from app.firmware_build import source_fingerprint
    build=current_project()['build']
    if not build or build['adapter']!='tvc-sil' or not build_is_current(build):
        raise RuntimeError('请先选择已编译且与源码匹配的完整 SIL 内核。')
    source_project=Path(build['project_path'])
    project=STAGE/'bundled/simulation-firmware/TVC_Electronics'
    for f in source_project.iterdir():
        if f.is_file() and (f.suffix.lower() in EXTS or f.name=='NetworkSecrets.example.h') and f.name!='NetworkSecrets.h':
            cp(f,project/f.name)
    cp(project/'NetworkSecrets.example.h',project/'NetworkSecrets.h')
    for entry in build['files']:
        name=entry['file']
        source=STAGE/'controllers/firmware_sil'/name[5:] if name.startswith('@sil/') else project/name
        if hashlib.sha256(source.read_bytes()).hexdigest()!=entry['sha256']:
            raise RuntimeError(f'随包源码与 SIL 不匹配：{name}')
    dest=STAGE/'bundled/sil'
    cp(Path(build['dll']),dest/'controller.dll')
    manifest={k:v for k,v in build.items() if k not in {'dll','project_path','log'}}
    manifest['firmware_fingerprint']=source_fingerprint(project)
    (dest/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False),encoding='utf-8')
    for source in sorted((ROOT/'work/neural_policies').glob('*/policy.json')):
        policy=json.loads(source.read_text(encoding='utf-8'))
        if policy['controller']!=build['fingerprint']:continue
        for name in ['policy.json','ppo.zip','policy_actor.h','report.json']:
            cp(source.parent/name,STAGE/'bundled/neural_policies'/source.parent.name/name)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--firmware',required=True,type=Path,help='待打包的实物飞控源码目录')
    parser.add_argument('--installer-only',action='store_true',help='仅生成 Windows 安装包')
    args=parser.parse_args()
    BUILD.mkdir(parents=True,exist_ok=True)
    if STAGE.exists():raise RuntimeError(f'构建目录已存在，请选择新的目录或人工核对：{STAGE}')
    STAGE.mkdir()
    # 清单明确列出可公开的程序代码；不收集实验记录、用户配置、缓存或私人遥测。
    for rel in ['app','controllers','frontend/src','frontend/dist','frontend/package.json','frontend/package-lock.json','frontend/tsconfig.json','frontend/tsconfig.app.json','frontend/tsconfig.node.json','frontend/vite.config.ts','frontend/index.html','meshes','mjcf','urdf','tools','reports/model_metadata.json','requirements-lock.txt','requirements-neural.txt','mass_parameters.json','README.md','TVC_Simulator_Project_Guide.md','TVC_安装说明.md','run_studio.py','TVC.ino','AGENTS.md']:
        src=ROOT/rel
        if src.exists():cp(src,STAGE/rel)
    # SIL 使用独立的虚拟密码；绝不打包开发者的实际网络配置。
    placeholder=(ROOT/'controllers/firmware_sil/NetworkSecrets.h').read_bytes()
    if b'#define TVC_WIFI_PASSWORD "SIL-LOCAL-ONLY"' not in placeholder:
        raise RuntimeError('SIL 网络占位配置与发行预期不符。')
    (STAGE/'controllers/firmware_sil/NetworkSecrets.h').write_bytes(placeholder)
    cp(args.firmware,STAGE/'firmware/TVC_Electronics')
    shutil.copy2(STAGE/'firmware/TVC_Electronics/NetworkSecrets.example.h',STAGE/'firmware/TVC_Electronics/NetworkSecrets.h')
    for name in ['work','runs','real_runs','tuning','reports']:(STAGE/name).mkdir(parents=True,exist_ok=True)
    bundle_simulation()
    if CACHED_RUNTIME.is_dir():
        # 复用已准备的运行时。Python 依赖另装入 staging，避免改写以前的构建。
        def runtime_ignore(directory,names):
            extra=set()
            if Path(directory)==CACHED_RUNTIME and 'chromium' in names:extra.add('chromium')
            if Path(directory)==CACHED_RUNTIME/'python/Lib' and 'site-packages' in names:extra.add('site-packages')
            return ignore(directory,names)|extra
        shutil.copytree(CACHED_RUNTIME,RUNTIME,ignore=runtime_ignore,copy_function=os.link)
    else:
        prepare_runtime()
    cp(TAURI_EXE,RUNTIME/'tauri/TVC Studio Tauri.exe')
    cp(ROOT/'.venv/Lib/site-packages',RUNTIME/'python/Lib/site-packages')
    source_zip=BUILD/f'TVC-Studio-{VERSION}-source.zip'
    if not args.installer_only:
        with zipfile.ZipFile(source_zip,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
            for base,dirs,names in os.walk(STAGE):
                dirs[:]=[d for d in dirs if Path(base)/d not in (RUNTIME,STAGE/'bundled/sil')]
                for name in names:
                    f=Path(base)/name
                    rel=f.relative_to(STAGE)
                    if name!='NetworkSecrets.h' or rel.as_posix()=='controllers/firmware_sil/NetworkSecrets.h':
                        z.write(f,rel)
    launcher=ROOT/'tools/windows-launcher.cs'
    csc=Path(os.environ['WINDIR'])/'Microsoft.NET/Framework64/v4.0.30319/csc.exe'
    subprocess.run([str(csc),'/nologo','/target:winexe','/reference:System.Windows.Forms.dll',f'/out:{STAGE / "TVC Studio.exe"}',str(launcher)],check=True)
    print('开始压缩独立安装包',flush=True)
    with (BUILD/'installer-build.log').open('wb') as log:
        subprocess.run([str(INNO),f'/DSourceDir={STAGE}',f'/DOutputDir={BUILD}',str(ROOT/'tools/windows-installer.iss')],stdout=log,stderr=subprocess.STDOUT,check=True)
    print('Installer:',BUILD/f'TVC-Studio-{VERSION}-Setup.exe',flush=True)
    if not args.installer_only:print('Source:',source_zip,flush=True)


def prepare_runtime():
    cp(BASE,RUNTIME/'python')
    cp(Path(r'C:\msys64\ucrt64'),RUNTIME/'mingw')
    cp(HOME/'AppData/Local/Programs/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe',RUNTIME/'arduino-cli.exe')
    for f in ['package_index.json','package_index.json.sig','library_index.json','library_index.json.sig']:
        cp(ARD/f,RUNTIME/'arduino-data'/f)
    cp(ARD/'packages/builtin',RUNTIME/'arduino-data/packages/builtin')
    cp(ARD/'packages/esp32/hardware/esp32/3.3.12',RUNTIME/'arduino-data/packages/esp32/hardware/esp32/3.3.12')
    for tool,version in [('esp-x32','2601'),('esp32s3-libs','3.3.12'),('esptool_py','5.3.1')]:
        cp(ARD/'packages/esp32/tools'/tool/version,RUNTIME/'arduino-data/packages/esp32/tools'/tool/version)
    for lib in ['ArduinoJson','WebSockets']:
        cp(HOME/'Documents/Arduino/libraries'/lib,RUNTIME/'arduino-user/libraries'/lib)


if __name__=='__main__':main()
