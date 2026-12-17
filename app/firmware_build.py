"""ESP32 固件离线编译；仅调用编译器，不操作串口或烧录。"""
import hashlib,json,os,shutil,subprocess,threading,time,uuid
from pathlib import Path
from .compiler import ROOT,build_environment,scan_project

FQBN='esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,FlashSize=16M,PSRAM=opi'
BUILD_ROOT=(ROOT/'work'/'firmware-build' if (ROOT/'runtime'/'arduino-cli.exe').is_file() else Path(r'D:\Code\TVC-Build')/'studio-firmware')
STATE=ROOT/'work/firmware_build.json'

def source_fingerprint(path):
    project=scan_project(path);digest=hashlib.sha256()
    for entry in sorted(project['files'],key=lambda f:f['path']):
        digest.update(entry['path'].encode());digest.update((Path(path)/entry['path']).read_bytes())
    return digest.hexdigest()

def find_cli():
    bundled=ROOT/'runtime'/'arduino-cli.exe'
    if bundled.is_file():return str(bundled)
    found=shutil.which('arduino-cli')
    if found:return found
    path=Path(os.environ.get('LOCALAPPDATA',''))/'Programs/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe'
    if not path.is_file():raise ValueError('未找到 arduino-cli，请安装 Arduino IDE 或将 arduino-cli 加入 PATH。')
    return str(path)

class FirmwareBuilder:
    def __init__(self):
        self.lock=threading.RLock()
        self.latest={'status':'ready','artifacts':[]}
        if STATE.is_file():
            self.latest=json.loads(STATE.read_text(encoding='utf-8'))
            if self.latest.get('status')=='running':
                self.latest.update(status='error',message='上次固件编译被中断，请重新编译。')

    def _save(self):
        STATE.parent.mkdir(parents=True,exist_ok=True)
        temp=STATE.with_suffix('.tmp');temp.write_text(json.dumps(self.latest,ensure_ascii=False,indent=2),encoding='utf-8');temp.replace(STATE)

    def status(self):
        with self.lock:
            result=dict(self.latest)
            if result.get('status')=='running':
                result['elapsed_s']=round(time.time()-result.get('started_ts',time.time()),1)
            log=Path(result.get('log_path',''))
            if log.is_file():
                with log.open('rb') as stream:
                    stream.seek(max(0,log.stat().st_size-16000));result['log']=stream.read().decode('utf-8',errors='replace')
                if result.get('status')=='running':
                    tail=result['log'].lower()
                    stages=[('linking everything together','链接固件'),('compiling core','编译 ESP32 核心'),('compiling libraries','编译依赖库'),('compiling sketch','编译飞控源码'),('detecting libraries','扫描依赖库')]
                    result['phase']=next((label for marker,label in stages if marker in tail),'准备编译环境')
            if result.get('status')=='completed':
                try:result['source_current']=source_fingerprint(result['project_path'])==result['fingerprint']
                except (OSError,ValueError):result['source_current']=False
            return result

    def start(self,path):
        project=scan_project(path);folder=Path(project['path'])
        if not (folder/(folder.name+'.ino')).is_file():raise ValueError('此目录没有与文件夹同名的 Arduino 主程序，无法编译 ESP32 固件。')
        cli=find_cli();fingerprint=source_fingerprint(folder)
        with self.lock:
            if self.latest['status']=='running':raise ValueError('已有 ESP32 固件编译正在进行。')
            build_id=time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6]
            output=BUILD_ROOT/build_id;output.mkdir(parents=True)
            self.latest={'id':build_id,'status':'running','project_path':str(folder),'firmware':project['firmware'],
                         'fqbn':FQBN,'output_dir':str(output),'fingerprint':fingerprint,'artifacts':[],
                         'started_at':time.strftime('%Y-%m-%d %H:%M:%S'),'started_ts':time.time(),'log_path':str(output/'compile.log'),
                         'message':'正在编译 ESP32-S3 固件…'}
            self._save()
            threading.Thread(target=self._run,args=(cli,folder,output),daemon=False).start()
            return self.status()

    def _run(self,cli,project,output):
        start=time.monotonic()
        try:
            command=[cli,'compile','--verbose','--fqbn',FQBN,'--build-path',str(output),str(project)]
            with (output/'compile.log').open('wb') as log:
                env=build_environment(output)
                if (ROOT/'runtime'/'arduino-cli.exe').is_file():
                    env['ARDUINO_DIRECTORIES_DATA']=str(ROOT/'runtime'/'arduino-data')
                    env['ARDUINO_DIRECTORIES_USER']=str(ROOT/'runtime'/'arduino-user')
                    env['ARDUINO_DIRECTORIES_DOWNLOADS']=str(ROOT/'work'/'arduino-downloads')
                process=subprocess.run(command,cwd=project,stdout=log,stderr=subprocess.STDOUT,env=env,
                    creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
            artifacts=[{'name':p.name,'bytes':p.stat().st_size} for p in sorted(output.glob('*.bin'))]
            success=process.returncode==0 and bool(artifacts)
            message='ESP32 固件编译完成，未执行烧录。' if success else 'ESP32 编译失败，请查看日志。'
            # 编译过程中源码发生变化时，产物可能来自混合版本，不能提供为可用固件。
            if success and source_fingerprint(project)!=self.latest['fingerprint']:
                success=False;message='编译期间源码发生变化，请停止修改后重新编译。'
            with self.lock:
                self.latest.update(status='completed' if success else 'error',message=message,
                    seconds=round(time.monotonic()-start,2),artifacts=artifacts if success else [],exit_code=process.returncode)
                self._save()
        except Exception as exc:
            with self.lock:
                self.latest.update(status='error',message=str(exc),seconds=round(time.monotonic()-start,2));self._save()

    def artifact(self,build_id,name):
        with self.lock:
            if self.latest.get('id')!=build_id or self.latest['status']!='completed':raise ValueError('未找到已完成的固件编译。')
            if Path(name).name!=name or name not in [p['name'] for p in self.latest['artifacts']]:raise ValueError('未找到固件文件。')
            path=Path(self.latest['output_dir'])/name
            if not path.is_file():raise ValueError('固件文件已被移动或删除，请重新编译。')
            return path
