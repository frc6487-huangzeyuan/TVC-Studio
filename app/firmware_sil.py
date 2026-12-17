"""完整 sketch 软件在环，宿主层替换硬件接口并适配旧固件的启动流程。

这不是 ESP32 指令集/双核调度仿真；不能用软件一致性替代硬件标定。
"""
import ctypes as ct
import hashlib,json,os,re,shutil,struct,subprocess,time,uuid,zlib
from pathlib import Path
from .compiler import ROOT,GXX,scan_project,save_state,compiler_environment
from .firmware_build import FirmwareBuilder,source_fingerprint

HOST=ROOT/'controllers/firmware_sil'
def without_legacy_preposition(sketch):
    if 'startupPreposition' not in sketch:
        return sketch
    if 'thrustTorque.prepare' in sketch:
        raise ValueError('此版飞控使用旧推力预定位，请换用已删除预定位的飞控源码。')
    # 只改 2.4 系列旧固件的 SIL 副本。保留 Arduino 输出和实际 ESP32 行为。
    replacements=[
        (r'^#include "StartupPreposition\.h"\n', ''),
        (r'^StartupPreposition startupPreposition;\n.*?^uint32_t prepositionAt=0;\n', ''),
        (r'^  if\(startupPreposition\.active\(\)\)\{.*?^  prepositionOwnedServos=prepositionResumeAuto=false;\n', ''),
        (r' \|\|\n    !strcmp\(fault,"PREPOSITION_MOVED"\) \|\| !strcmp\(fault,"PREPOSITION_TIMEOUT"\)( \|\||;)\n',
         r'\1\n'),
        ('^      // 自动模式启动前保持电调停止脉宽[^\n]*\n'
         r'      if\(startupPreposition\.active\(\)\)\{.*?^      if\(escArming && !startupPreposition\.active\(\).*?\n',
         '''      if(escArming && !fault[0]){
        if(operatingMode==MODE_ATTITUDE && !gimbalTiltValid)latchFault("ATTITUDE_INVALID");
        else if(millis()-armAt>=armHold){
          if(operatingMode==MODE_ATTITUDE && !imuFresh(nowUs))latchFault("IMU_TIMEOUT");
          else{
            if(operatingMode==MODE_ATTITUDE && !autoEnabled){
              automaticPid.reset();autoEnabled=true;
              if(!servoEnabled){
                servoEnabled=true;
                for(int i=0;i<2;++i){servoActual[i]=servoTarget[i]=SERVO_CENTER_US;pulse(i,SERVO_CENTER_US);}
              }
            }
            escArming=false;escArmed=true;
          }
        }
      }
'''),
        (r'^        if\(operatingMode==MODE_ATTITUDE\)\{\n +prepositionOwnedServos=.*?^        \}\n(?=      \}\n    \} else if\(!strcmp\(command,"esc"\)\))',
         '        escSignalEnabled=true;escActual=escTarget=escStop;pulse(2,escStop);escArming=true;armAt=millis();ok=true;reason="ARMING";\n'),
        (r'^      else if\(startupPreposition\.active\(\)\)reason="PREPOSITION_ACTIVE";',
         '      else if(escArming)reason="ESC_ARMING";'),
        (r'^  control\["preposition_active"\]=startupPreposition\.active\(\);control\["preposition_wait_ms"\]=PREPOSITION_SETTLE_MS;\n', ''),
    ]
    for pattern,replacement in replacements:
        sketch,count=re.subn(pattern,replacement,sketch,flags=re.M|re.S)
        if count!=1:raise ValueError('旧飞控启动流程与 SIL 适配不匹配。')
    return sketch

def build_firmware_sil(path,persist=True):
    project=scan_project(path);p=Path(project['path'])
    fw=FirmwareBuilder().status()
    if fw.get('status')!='completed' or fw.get('project_path')!=str(p) or not fw.get('source_current'):
        raise ValueError('完整飞控 SIL 需要先成功编译当前工程的 ESP32 固件，以使用官方生成的完整 sketch。请先点击 ESP32 固件编译。')
    generated=Path(fw['output_dir'])/'sketch'/(p.name+'.ino.cpp')
    if not generated.is_file():raise ValueError('未找到 Arduino 生成的 sketch，请重新编译 ESP32 固件。')
    original_sketch=generated.read_bytes()
    # 当前工程原样使用 Arduino 的完整预处理输出，只有旧版才需要兼容转换。
    legacy=b'startupPreposition' in original_sketch
    host_sketch=without_legacy_preposition(generated.read_text(encoding='utf-8')).encode('utf-8') if legacy else original_sketch
    gimbal_header=(p/'GimbalControl.h').read_text(encoding='utf-8-sig',errors='replace')
    axis_mapping='swapped' if re.search(r'\bx\s*=\s*measuredY\b',gimbal_header) else 'aligned'
    bundled_json=ROOT/'runtime'/'arduino-user'/'libraries'/'ArduinoJson'/'src'
    json_root=bundled_json if bundled_json.is_dir() else Path(os.environ['USERPROFILE'])/'Documents/Arduino/libraries/ArduinoJson/src'
    if not (json_root/'ArduinoJson.h').is_file():raise ValueError('未找到固件使用的 ArduinoJson 头文件库。')
    build_id=time.strftime('%Y%m%d-%H%M%S')+'-sil-'+uuid.uuid4().hex[:6]
    folder=ROOT/'work/controllers'/build_id;source=folder/'source';source.mkdir(parents=True)
    # 只读固件工程；绝不复制真实网络密码、WebAssets 或构建目录。
    files=[]
    for f in sorted(p.glob('*')):
        if f.suffix not in {'.h','.hpp','.ino'} or f.name in {'NetworkSecrets.h','WebAssets.h'}:continue
        shutil.copy2(f,source/f.name)
        files.append({'file':f.name,'sha256':hashlib.sha256(f.read_bytes()).hexdigest()})
    (source/'TVC_Electronics.ino.cpp').write_bytes(host_sketch)
    shutil.copytree(HOST,source/'host')
    # NetworkTransport.h 引用本地占位密码，不读取实际凭据内容。
    shutil.copy2(HOST/'NetworkSecrets.h',source/'NetworkSecrets.h')
    shutil.copytree(json_root,source/'arduinojson')
    for f in sorted(HOST.rglob('*')):
        if f.is_file():files.append({'file':'@sil/'+f.relative_to(HOST).as_posix(),'sha256':hashlib.sha256(f.read_bytes()).hexdigest()})
    dll=folder/'controller.dll';start=time.monotonic()
    command=[str(GXX),'-std=c++17','-O2','-shared','-static','-static-libgcc','-static-libstdc++',
             '-DARDUINOJSON_ENABLE_ARDUINO_STRING=0','-DARDUINOJSON_ENABLE_ARDUINO_STREAM=0',
             '-I',str(source/'host'),'-I',str(source),'-I',str(source/'arduinojson'),
             str(source/'host/runtime.cpp'),'-o',str(dll)]
    result=subprocess.run(command,capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=120,env=compiler_environment(folder),
        creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    log=result.stdout+'\n'+result.stderr;(folder/'build.log').write_text(log,encoding='utf-8')
    if result.returncode:raise ValueError('完整飞控 SIL 编译失败\n'+log[-12000:])
    if source_fingerprint(p)!=fw['fingerprint']:raise ValueError('SIL 编译期间飞控源码已变更，请重新编译。')
    fingerprint_data={'files':files,'startup':'esc_hold_only'}
    fingerprint=hashlib.sha256(json.dumps(fingerprint_data,sort_keys=True).encode()).hexdigest()
    build={'id':build_id,'dll':str(dll),'fingerprint':fingerprint,'files':files,'seconds':round(time.monotonic()-start,3),
           'compiled_at':time.strftime('%Y-%m-%d %H:%M:%S'),'adapter':'tvc-sil','project_path':str(p),'log':log,
           'scope':'完整 .ino 源码仿真 · Arduino / FreeRTOS 虚拟外设'+('（旧版启动兼容）' if legacy else ''),
           'sketch_mode':'legacy' if legacy else 'original',
           'axis_mapping':axis_mapping,
           'firmware_build_id':fw['id'],'firmware_fingerprint':fw['fingerprint'],
           'generated_sha256':hashlib.sha256(original_sketch).hexdigest(),
           'startup':'esc_hold_only'}
    (folder/'manifest.json').write_text(json.dumps(build,ensure_ascii=False,indent=2),encoding='utf-8')
    if persist:save_state({'project':project,'build':build})
    return {'project':project,'build':build}

def sil_build_is_current(build):
    if build.get('startup')!='esc_hold_only' or not Path(build['dll']).is_file():return False
    p=Path(build['project_path'])
    for entry in build['files']:
        name=entry['file'];f=HOST/name[5:] if name.startswith('@sil/') else p/name
        if not f.is_file() or hashlib.sha256(f.read_bytes()).hexdigest()!=entry['sha256']:return False
    return source_fingerprint(p)==build['firmware_fingerprint']

class FirmwareSIL:
    """每次实验在独立进程加载一次，所有调用须在同一 OS 线程执行。"""
    def __init__(self,dll,nvs=None):
        self.lib=ct.CDLL(dll);self.seq=0;self.frames=[];self.telemetry=None
        self.session='studio-sil-session';self.events=[]
        for name in ('sil_observe','sil_drain','sil_drain_serial2','sil_nvs','sil_error'):
            function=getattr(self.lib,name,None)
            if function is not None:function.restype=ct.c_char_p
        self.lib.sil_boot.argtypes=[ct.c_char_p]
        self.lib.sil_advance.argtypes=[ct.c_uint64]
        self.lib.sil_time.restype=ct.c_uint64
        self.lib.sil_receive.argtypes=[ct.c_char_p]
        self.lib.sil_imu.argtypes=[ct.c_int,ct.POINTER(ct.c_double),ct.POINTER(ct.c_double),ct.c_int,ct.c_int,ct.c_int]
        self.check(self.lib.sil_boot(json.dumps(nvs or {}).encode()))
        self.now=int(self.lib.sil_time());self.observe()

    def check(self,code):
        if code:raise RuntimeError(self.lib.sil_error().decode('utf-8',errors='replace'))

    def observe(self):
        self.state=json.loads(self.lib.sil_observe());return self.state

    def imu(self,source,accel,gyro,present=True,read_error=False,interrupt=True):
        self.lib.sil_imu(source,(ct.c_double*3)(*accel),(ct.c_double*3)(*gyro),present,read_error,interrupt)

    def advance(self,microseconds=1000):
        self.now+=microseconds;self.check(self.lib.sil_advance(self.now));self.drain();return self.observe()

    def drain(self):
        for line in self.lib.sil_drain().decode('utf-8',errors='replace').splitlines():
            if not line or line.startswith('#'):continue
            payload,crc=line.rsplit('\t',1)
            if zlib.crc32(payload.encode())!=int(crc,16):raise RuntimeError('SIL 遥测 CRC 校验失败。')
            frame=json.loads(payload);self.frames.append(frame)
            if frame['type']=='telemetry':self.telemetry=frame
        # 防止长实验无限积累遥测；操作记录另存 events。
        self.frames=self.frames[-30:]

    def drain_serial2(self):
        """返回本次推进期间 GPIO5 实际写出的 LX-824 字节，不把内部状态当作线路数据。"""
        function=getattr(self.lib,'sil_drain_serial2',None)
        if function is None:return b''
        text=function().decode('ascii')
        return bytes.fromhex(text) if text else b''

    def send(self,cmd,**fields):
        self.observe();self.seq+=1
        body={'v':10,'session':self.session,'seq':self.seq,'cmd':cmd,'boot':self.state['boot'],
              'epoch':self.state['epoch'],'device_t_us':self.now,**fields}
        payload=json.dumps(body,separators=(',',':'),ensure_ascii=False)
        line=f'{payload}\t{zlib.crc32(payload.encode()):08x}\n'
        self.lib.sil_receive(line.encode())
        return self.seq

    def command(self,cmd,**fields):
        seq=self.send(cmd,**fields);reply=None
        # 固件每次 loop 最多接收 512 字节；模型参数较长时需要多个调度周期。
        for _ in range(10):
            self.advance()
            reply=next((f for f in reversed(self.frames) if f['type']=='ack' and f['request_seq']==seq),None)
            if reply is not None:break
        self.events.append({'at_us':self.now,'command':cmd,'reply':reply})
        if not reply or not reply['ok']:raise RuntimeError(f'仿真固件拒绝 {cmd}: '+str(reply and reply['reason']))
        return reply

    def nvs(self):return json.loads(self.lib.sil_nvs())
