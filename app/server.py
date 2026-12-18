import asyncio,json,threading,subprocess,base64,os
from contextlib import asynccontextmanager
from pathlib import Path
from fastapi import FastAPI,HTTPException,Request,WebSocket,WebSocketDisconnect
from fastapi.responses import FileResponse,Response,JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel
from . import ide,ide_language,ide_debug,ide_analysis,ide_git
from .compiler import ROOT,DEFAULT_PROJECT,SUBMODULE_PROJECT,BUNDLED_SIMULATION_PROJECT,current_project,bundled_project,save_state,scan_project,read_source,build_project,build_is_current
from .simulation import Experiment,SimulationManager,META,device_model,parameter_preview
from .tuning import TuningManager,TuningRequest,GAINS,ACTIVE
from .real_recording import RealRecorder,export_csv
from .real_transport import device_info,proxy_device,allowed_local_origin
from .native_console import native_control,console_asset
from .firmware_build import FirmwareBuilder
from .firmware_sil import build_firmware_sil

manager=None
tuner=None
recorder=RealRecorder(ROOT/'real_runs')
record_socket=None
execution_lock=threading.RLock()
firmware_builder=FirmwareBuilder()
@asynccontextmanager
async def lifespan(app):
    global manager,tuner
    manager=SimulationManager();tuner=TuningManager()
    yield
    if recorder.status()['status']=='recording':recorder.stop('interrupted')
    tuner.close();manager.close()
app=FastAPI(title='TVC Studio',lifespan=lifespan)

class ProjectRequest(BaseModel):path:str
class SourceRequest(BaseModel):project:str;file:str
class AdapterRequest(BaseModel):content:str
class ActionRequest(BaseModel):action:str;x:float=0;y:float=.15
class TrainingSelection(BaseModel):id:str
class RecordStart(BaseModel):transport:str

def wrap_error(fn):
    try:return fn()
    except (ValueError,OSError,subprocess.TimeoutExpired) as e:raise HTTPException(400,str(e))

FIELD_LABELS={'throttle_pct':'基准油门','max_thrust_n':'满油门推力','mass_scale':'质量倍率','cg_offset_mm':'重心偏移',
 'bearing_damping':'轴承阻尼','servo_tau_s':'舵机时间常数','servo_torque_nm':'舵机扭矩','servo_speed_deg_s':'舵机速度',
 'motor_tau_s':'电机时间常数','slew_us':'指令限速','correction_limit_deg':'最大修正角','gyro_noise_dps':'陀螺噪声',
 'accel_noise_g':'加速度噪声','latency_ms':'测量延迟','drop_pct':'丢帧率','imu_height_mm':'IMU 高度',
 'azimuth_trim_deg':'方位零位微调','initial_azimuth_deg':'方位初始角','initial_elevation_deg':'俯仰初始角',
 'thrust_curve':'推力曲线','thrust_mode':'推力模式','max_rpm':'最大转速','body_overrides':'刚体覆盖',
 'hardware_masses_g':'舵机与无刷电机质量','trim_x_deg':'X 配平偏转','trim_y_deg':'Y 配平偏转',
 'target_x_deg':'X 目标倾角','target_y_deg':'Y 目标倾角',
 'neural_policy_id':'神经网络策略','model_accel_limit_dps2':'角加速度上限',
 'cg_compensation_enabled':'重心偏移补偿','cg_comp_gain':'补偿学习增益','cg_comp_limit_deg':'补偿幅值上限','cg_comp_deadband_deg':'补偿死区','cg_comp_leak_per_s':'补偿泄漏','cg_comp_rate_limit_dps':'补偿变化限速'}

def short_value(value):
    if isinstance(value,bool):return '开' if value else '关'
    if isinstance(value,(int,float)):return f'{value:g}'
    text=json.dumps(value,ensure_ascii=False) if isinstance(value,(list,dict)) else str(value)
    return text if len(text)<=28 else text[:25]+'…'

@app.get('/api/bootstrap')
def bootstrap():
    state=current_project()
    if Path(state['project']['path']).is_dir():
        state['project']=scan_project(state['project']['path'])
    state['build_current']=build_is_current(state.get('build'))
    settings=ROOT/'work/studio_settings.json'
    cfg=Experiment(**json.loads(settings.read_text(encoding='utf-8'))).model_dump() if settings.exists() else Experiment().model_dump()
    packaged=scan_project(SUBMODULE_PROJECT) if BUNDLED_SIMULATION_PROJECT.is_dir() and SUBMODULE_PROJECT.is_dir() else None
    return {'version':'0.1.2','bundled_sil':(ROOT/'bundled/sil/manifest.json').is_file(),
            'packaged_firmware':{'path':packaged['path'],'version':packaged['firmware'],
                                 'simulation_project':str(BUNDLED_SIMULATION_PROJECT)} if packaged else None,
            'project':state['project'],'build':state.get('build'),
            'build_current':state['build_current'],'config':cfg,'model':META,
            'frame':manager.poll(),'root':str(ROOT),'abi_header':(ROOT/'controllers/sim_api.h').read_text(encoding='utf-8')}

@app.post('/api/project/scan')
@app.post('/api/project/refresh')
def project_scan(body:ProjectRequest):
    with execution_lock:
        project=wrap_error(lambda:scan_project(body.path));old=current_project()
        state={'project':project,'build':old.get('build') if old['project']['path']==project['path'] else None}
        save_state(state);return state|{'build_current':build_is_current(state.get('build'))}

@app.post('/api/project/choose-folder')
def choose_project_folder(body:ProjectRequest,request:Request):
    local_request(request)
    # 本地 Windows 文件夹对话框；路径通过环境变量传递，避免作为 PowerShell 代码执行。
    script = r"""
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
Add-Type -AssemblyName System.Windows.Forms
$dialog = [System.Windows.Forms.FolderBrowserDialog]::new()
$dialog.Description = '选择飞控工程文件夹'
$dialog.ShowNewFolderButton = $false
if (Test-Path -LiteralPath $env:TVC_STUDIO_INITIAL_FOLDER -PathType Container) { $dialog.SelectedPath = $env:TVC_STUDIO_INITIAL_FOLDER }
$owner = [System.Windows.Forms.Form]::new()
$owner.TopMost = $true
$owner.ShowInTaskbar = $false
$owner.StartPosition = 'CenterScreen'
try { if ($dialog.ShowDialog($owner) -eq [System.Windows.Forms.DialogResult]::OK) { [Console]::Out.Write($dialog.SelectedPath) } }
finally { $dialog.Dispose(); $owner.Dispose() }
"""
    encoded=base64.b64encode(script.encode('utf-16le')).decode('ascii')
    env=os.environ.copy();env['TVC_STUDIO_INITIAL_FOLDER']=body.path
    result=subprocess.run(['powershell.exe','-NoProfile','-STA','-EncodedCommand',encoded],capture_output=True,env=env,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    if result.returncode:raise HTTPException(500,'打开文件夹选择窗口失败：'+result.stderr.decode('utf-8',errors='replace')[-1000:])
    return {'path':result.stdout.decode('utf-8',errors='replace').strip()}

@app.post('/api/project/source')
def project_source(body:SourceRequest):return {'content':wrap_error(lambda:read_source(body.project,body.file))}

@app.post('/api/project/build')
def project_build(body:ProjectRequest):
    with execution_lock:
        return wrap_error(lambda:build_project(body.path))|{'build_current':True}

@app.post('/api/project/build-sil')
def project_build_sil(body:ProjectRequest,request:Request):
    local_request(request)
    with execution_lock:
        if manager.poll()['status'] in ['running','paused','starting'] or tuner.poll()['status'] in ACTIVE:
            raise HTTPException(400,'请先停止实验与参数优化，再切换飞控运行方式。')
        return wrap_error(lambda:build_firmware_sil(body.path))|{'build_current':True}

@app.get('/api/firmware/build')
def firmware_build_state():return firmware_builder.status()

@app.post('/api/firmware/build')
def firmware_build_start(body:ProjectRequest,request:Request):
    local_request(request)
    return wrap_error(lambda:firmware_builder.start(body.path))

@app.get('/api/firmware/build/{build_id}/{name}')
def firmware_artifact(build_id:str,name:str):
    path=wrap_error(lambda:firmware_builder.artifact(build_id,name))
    return FileResponse(path,media_type='application/octet-stream',filename=name)

@app.get('/api/adapter/template')
def template():return {'content':(ROOT/'controllers/example/sim_controller.cpp').read_text(encoding='utf-8')}

@app.post('/api/adapter/save')
def save_adapter(body:AdapterRequest):
    with execution_lock:
        if len(body.content)>500000:raise HTTPException(400,'适配器源码过大。')
        path=ROOT/'controllers/custom';path.mkdir(exist_ok=True)
        (path/'sim_controller.cpp').write_text(body.content,encoding='utf-8')
        project=scan_project(path);save_state({'project':project,'build':None});return {'project':project,'build':None,'build_current':False}

@app.post('/api/project/use-bundled-sil')
def use_bundled_sil(request:Request):
    local_request(request)
    with execution_lock:
        if manager.poll()['status'] in ['running','paused','starting'] or tuner.poll()['status'] in ACTIVE:
            raise HTTPException(400,'请先停止实验与参数优化。')
        state=bundled_project()
        if state is None:raise HTTPException(400,'随包仿真内核缺失，或其飞控源码已有改动。')
        save_state(state)
        return state|{'build_current':True}

@app.get('/api/neural-policies')
def neural_policies():
    from .neural_policy import policy_list
    return policy_list()


@app.post('/api/simulation/start')
def start(cfg:Experiment):
    with execution_lock:
        if tuner.poll()['status'] in ACTIVE:raise HTTPException(400,'请先停止参数优化，再开始实验。')
        state=current_project()
        if not build_is_current(state.get('build')):raise HTTPException(400,'源码尚未编译，或编译后已有改动。请先编译接入当前工程。')
        if cfg.target_active and state.get('build',{}).get('adapter')!='tvc-sil':
            raise HTTPException(400,'指定目标倾角仅支持完整飞控 SIL 角度 PID；当前控制器为原生或自定义接口，请将目标设为零。')
        if cfg.neural_policy_id:
            from .neural_policy import read_policy
            if state['build']['adapter']!='tvc-sil' or cfg.use_truth:
                raise HTTPException(400,'神经网络实验需要完整飞控 SIL 和模拟 IMU。')
            wrap_error(lambda:read_policy(cfg.neural_policy_id,cfg,state['build']))
        result=wrap_error(lambda:manager.start(cfg,state['build']))
        (ROOT/'work/studio_settings.json').write_text(json.dumps(cfg.model_dump(),ensure_ascii=False,indent=2),encoding='utf-8')
        return result

@app.post('/api/tuning/start')
def tuning_start(body:TuningRequest):
    if body.experiment.neural_policy_id:
        raise HTTPException(400,'固定 PID 调参前请在实验台选择 PID 基线。')
    with execution_lock:
        if manager.poll()['status'] in ['running','paused','starting']:raise HTTPException(400,'请先停止实验，再开始训练。')
        state=current_project();build=state.get('build')
        if not build_is_current(build):raise HTTPException(400,'请先编译接入当前工程。')
        if build['adapter'] not in ('tvc','tvc-sil'):raise HTTPException(400,'当前调参器仅支持 TVC 飞控及其仿真适配器。')
        if build['adapter']=='tvc-sil' and body.experiment.use_truth:raise HTTPException(400,'真实飞控训练只支持模拟 IMU 输入。')
        return wrap_error(lambda:tuner.start(body,build))

@app.get('/api/tuning/state')
def tuning_state():return tuner.poll()

@app.get('/api/tuning/history')
def tuning_history():
    current=((current_project().get('build') or {}).get('fingerprint') or '')
    records=[]
    for path in (ROOT/'tuning').glob('*/result.json'):
        try:
            item=json.loads(path.read_text(encoding='utf-8'))
            if item.get('id')!=path.parent.name or item.get('status') in ACTIVE:continue
            candidate=(item.get('validation') or {}).get('candidate') or {}
            trained=str((item.get('build') or {}).get('fingerprint') or '')
            records.append({'id':item['id'],'status':item.get('status'),'created_at':item.get('created_at'),
                            'stable_count':candidate.get('stable_count'),'case_count':candidate.get('case_count'),
                            # 控制器指纹不同的记录不能载入：在列表里直接标出来，避免选中后才报错。
                            'matches':bool(trained) and trained==current})
        except (OSError,ValueError,TypeError):continue
    # 目录名不一定是时间戳，按记录内的创建时间排序，最新训练排在最前。
    records.sort(key=lambda r:r.get('created_at') or '',reverse=True)
    return records[:40]

@app.post('/api/tuning/select')
def tuning_select(body:TrainingSelection):
    with execution_lock:return wrap_error(lambda:tuner.select(body.id))

def local_request(request:Request):
    if request.headers.get('host') not in ('127.0.0.1:18768','localhost:18768'):
        raise HTTPException(403,'仅允许本地控制台访问。')
    origin=request.headers.get('origin')
    if origin and origin not in ('http://127.0.0.1:18768','http://localhost:18768'):
        raise HTTPException(403,'仅允许本地控制台访问。')

@app.post('/api/ide/workspace')
def ide_workspace(body:ProjectRequest,request:Request):
    local_request(request)
    with execution_lock:
        return wrap_error(lambda:ide.workspace(body.path))

@app.post('/api/ide/save')
def ide_save(body:ide.SaveRequest,request:Request):
    local_request(request)
    with execution_lock:
        return wrap_error(lambda:ide.save(body))

@app.post('/api/ide/format')
def ide_format(body:ide.FormatRequest,request:Request):
    local_request(request)
    return wrap_error(lambda:ide.format_source(body.content))

@app.post('/api/ide/analyze')
def ide_analyze(body:ide_analysis.AnalysisRequest,request:Request):
    local_request(request)
    return wrap_error(lambda:ide_analysis.analyze(body))

@app.post('/api/ide/git/{action}')
def ide_git_action(action:str,body:ide_git.GitRequest,request:Request):
    local_request(request)
    actions={'status':ide_git.status,'diff':ide_git.diff,'stage':ide_git.stage,'unstage':ide_git.unstage,'commit':ide_git.commit}
    if action not in actions:raise HTTPException(404,'不支持的 Git 操作。')
    return wrap_error(lambda:actions[action](body))

@app.post('/api/ide/snapshot')
def ide_snapshot(body:SourceRequest,request:Request):
    local_request(request)
    return wrap_error(lambda:ide.snapshot(body.project,body.file))

@app.post('/api/ide/compile')
def ide_compile(body:ide.CompileRequest,request:Request):
    local_request(request)
    with execution_lock:
        if manager.poll()['status'] in ('running','paused','starting') or tuner.poll()['status'] in ACTIVE:
            raise HTTPException(409,'请先停止正在运行的实验或调参。')
        state,reused=wrap_error(lambda:ide.compile_source(body))
        save_state(state)
        result=wrap_error(lambda:manager.start(body.run,state['build'],capture_pose=True)) if body.run else None
        return state|{'build_current':True,'reused':reused,'run':result}

@app.websocket('/api/ide/debug')
async def ide_debug_session(ws:WebSocket):
    if not allowed_local_origin(ws):
        await ws.close(code=1008)
        return
    await ide_debug.session(ws)

@app.websocket('/api/ide/language')
async def ide_language_session(ws:WebSocket):
    if not allowed_local_origin(ws):
        await ws.close(code=1008)
        return
    await ide_language.session(ws)

@app.get('/api/real/model')
def real_model():
    return device_model()

@app.get('/api/real/device')
async def real_device(request:Request):
    local_request(request);info=await device_info()
    return JSONResponse({**info,'ws_url':f"ws://{request.headers['host']}/api/real/ws"},headers={'Cache-Control':'no-store'})

@app.websocket('/api/real/ws')
async def real_socket(ws:WebSocket):await proxy_device(ws)

@app.post('/api/real/record/start')
def real_record_start(body:RecordStart,request:Request):
    local_request(request);return wrap_error(lambda:recorder.start(body.transport))

@app.get('/api/real/record/status')
def real_record_status(request:Request):
    local_request(request);return recorder.status()

@app.post('/api/real/record/stop')
def real_record_stop(request:Request):
    local_request(request);return wrap_error(lambda:recorder.stop())

@app.websocket('/api/real/record/ws/{record_id}')
async def real_record_socket(ws:WebSocket,record_id:str):
    global record_socket
    if not allowed_local_origin(ws) or recorder.status().get('id')!=record_id or recorder.status()['status']!='recording' or record_socket:
        await ws.close(code=1008);return
    record_socket=record_id;reason='disconnected'
    try:
        await ws.accept()
        while True:
            message=await ws.receive_json()
            if not isinstance(message,dict):raise ValueError('采集数据格式不正确。')
            if message.get('type')=='stop':reason='stopped';break
            if message.get('type')!='telemetry':raise ValueError('不支持的数据类型。')
            recorder.append(message.get('transport'),message.get('packet'))
    except WebSocketDisconnect:pass
    except (ValueError,TypeError,KeyError) as exc:
        reason='error'
        try:await ws.send_json({'type':'error','message':str(exc)})
        except RuntimeError:pass
    finally:
        if recorder.status().get('id')==record_id and recorder.status()['status']=='recording':recorder.stop(reason)
        record_socket=None
        try:await ws.close()
        except RuntimeError:pass

@app.get('/api/real/records')
def real_records(request:Request):
    local_request(request);items=[]
    for path in sorted((ROOT/'real_runs').glob('*/metadata.json'),reverse=True):
        try:items.append(json.loads(path.read_text(encoding='utf-8')))
        except (OSError,ValueError):continue
    return items

@app.get('/api/real/records/{record_id}/{format}')
def real_record_download(record_id:str,format:str,request:Request):
    local_request(request)
    if Path(record_id).name!=record_id or record_id in ('.','..') or format not in ('jsonl','csv'):
        raise HTTPException(404,'未找到记录。')
    folder=ROOT/'real_runs'/record_id;source=folder/'telemetry.jsonl'
    if not source.is_file():raise HTTPException(404,'未找到记录。')
    if recorder.status().get('id')==record_id and recorder.status()['status']=='recording':
        raise HTTPException(400,'请先结束采集再导出。')
    path=source if format=='jsonl' else export_csv(folder)
    return FileResponse(path,filename=f'{record_id}.{format}',media_type='text/csv' if format=='csv' else 'application/x-ndjson')

@app.get('/api/tuning/comparison/{training_id}')
def tuning_comparison(training_id:str):
    if Path(training_id).name!=training_id or training_id in ('.','..'):
        raise HTTPException(404,'未找到训练对比记录。')
    path=ROOT/'tuning'/training_id/'comparison.json'
    if not path.is_file():raise HTTPException(404,'该训练没有三维对比记录。')
    return FileResponse(path,media_type='application/json')

@app.post('/api/tuning/stop')
def tuning_stop():return wrap_error(tuner.stop)

@app.post('/api/tuning/apply')
def tuning_apply(cfg:Experiment,stop_running:bool=False):
    with execution_lock:
        result=tuner.poll()
        if result['status'] in ACTIVE:raise HTTPException(400,'请先停止训练，再载入候选参数。')
        gains=result.get('best_gains')
        expected=set(GAINS)|({'correction_limit_deg'} if (result.get('request') or {}).get('optimize_limit') else set())
        if result['status'] not in ['completed','stopped'] or not result.get('evaluated') or not isinstance(gains,dict) or set(gains)!=expected:
            raise HTTPException(400,'尚无已评估的候选参数可载入。请先训练至少一组参数。')
        state=current_project();build=state.get('build')
        trained=str((result.get('build') or {}).get('fingerprint') or '')
        current=str((build or {}).get('fingerprint') or '')
        if not build_is_current(build) or not trained or trained!=current:
            raise HTTPException(400,f'当前控制器与训练快照不一致（训练 {trained[:8] or "未知"} / 当前 {current[:8] or "未知"}）。'
                                    '请重新编译并训练，或在“训练记录”中换用与该控制器匹配的记录。')
        snapshot=(result.get('request') or {}).get('experiment')
        if not isinstance(snapshot,dict) or not snapshot:
            raise HTTPException(400,'该训练记录缺少实验条件，无法载入；请重新训练。')
        snapshot=dict(snapshot)
        # 旧模型记录的加速度上限来自标定快照，不能按新默认值重解释。
        if snapshot.get('control_law')=='model' and 'model_accel_limit_dps2' not in snapshot:
            snapshot['model_accel_limit_dps2']=(result.get('model_compensation') or {}).get('acceleration_limit',15.)
        try:recorded=Experiment(**snapshot)
        except ValueError as exc:raise HTTPException(400,f'该训练记录的实验条件已不适用：{exc}')
        # 控制律、模型加速度上限与姿态输入源属于候选自身的定义，由记录决定，不参与“工况已改变”的比较。
        ignored=expected|{'duration_s','initial_x_deg','initial_y_deg','realtime','seed','control_law','use_truth','target_x_deg','target_y_deg'}
        if recorded.control_law=='model':ignored.add('model_accel_limit_dps2')
        current_view=cfg.model_dump(exclude=ignored);recorded_view=recorded.model_dump(exclude=ignored)
        changed=[k for k in recorded_view if current_view.get(k)!=recorded_view[k]]
        if changed:
            shown='、'.join(f'{FIELD_LABELS.get(k,k)}（当前 {short_value(current_view.get(k))} / 训练 {short_value(recorded_view[k])}）'
                           for k in changed[:4])
            more='' if len(changed)<=4 else f' 等 {len(changed)} 项'
            raise HTTPException(400,f'工况已改变，该候选不适用于当前实验台：{shown}{more}。'
                                    '请把这些参数改回训练时的取值，或用当前工况重新训练。')
        if recorded.control_law=='model':
            from .model_control import model_compensation
            if result.get('model_compensation')!=model_compensation(recorded):
                raise HTTPException(400,'模型换算标定与训练记录不一致，请重新训练。')
        # 增益只在训练时所用的控制律下有单位含义（模型换算为 °/s²，角度 PID 为舵机度/机体度），
        # 姿态输入源同样决定候选的验证条件；两者都随记录恢复，而不是要求先手动改。
        applied=cfg.model_dump()|gains|{'control_law':recorded.control_law,'use_truth':recorded.use_truth}
        if recorded.control_law=='model':applied['model_accel_limit_dps2']=recorded.model_accel_limit_dps2
        updated=Experiment(**applied)
        if manager.poll()['status'] in ['running','paused','starting']:
            if not stop_running:raise HTTPException(400,'实验正在运行，请使用“停止实验并载入候选”。')
            manager.close();manager.poll()
        (ROOT/'work/studio_settings.json').write_text(json.dumps(updated.model_dump(),ensure_ascii=False,indent=2),encoding='utf-8')
        message='候选 PID 已载入仿真配置' if result.get('recommended') else '候选 PID 已载入仿真配置；独立验证未通过，仍需试验'
        restored=[]
        if updated.control_law!=cfg.control_law:
            restored.append(f"控制律改为{'模型换算' if updated.control_law=='model' else '角度 PID'}")
        if updated.use_truth!=cfg.use_truth:
            restored.append(f"{'开启' if updated.use_truth else '关闭'}“直接使用真实姿态”")
        if restored:message+='；已按训练条件恢复：'+'、'.join(restored)
        return {'config':updated.model_dump(),'recommended':bool(result.get('recommended')),
                'control_law':updated.control_law,'message':message}

@app.post('/api/parameters/preview')
def preview_parameters(cfg:Experiment):
    return wrap_error(lambda:parameter_preview(cfg))

@app.post('/api/parameters/save')
def save_parameters(cfg:Experiment):
    if manager.poll()['status'] in ['running','paused','starting']:
        raise HTTPException(400,'请先停止实验，再保存模型参数。')
    parameter_preview(cfg)
    (ROOT/'work/studio_settings.json').write_text(json.dumps(cfg.model_dump(),ensure_ascii=False,indent=2),encoding='utf-8')
    return {'config':cfg.model_dump()}

@app.post('/api/simulation/action')
def action(body:ActionRequest):
    if body.action not in ['pause','resume','stop','disturb','step']:raise HTTPException(400,'未知实验操作。')
    if abs(body.x)>2 or abs(body.y)>2:raise HTTPException(400,'扰动力矩范围为 ±2 N·m。')
    wrap_error(lambda:manager.command(body.action,x=body.x,y=body.y));return {'ok':True}

@app.get('/api/simulation/state')
def state():return manager.poll()

@app.get('/api/cg-estimate/status')
def cg_estimate_status():
    # 估算核心由 app.cg_estimator 提供；只报告最近观测解算状态，不读取配重舵机或仿真真值。
    from .cg_runtime import module_status
    return module_status()

@app.websocket('/api/cg-estimate/ws')
async def cg_estimate_socket(ws:WebSocket):
    """把真实飞控遥测经白名单投影送入独立估算会话。"""
    if not allowed_local_origin(ws):
        await ws.close(code=1008);return
    await ws.accept()
    from .cg_runtime import CgObservationStream,real_observation
    stream=CgObservationStream()
    try:
        await ws.send_json({'type':'estimate','estimate':stream.last})
        while True:
            message=await ws.receive_json()
            if not isinstance(message,dict):
                await ws.send_json({'type':'estimate','estimate':stream.observe(None,'控制消息格式无效')});continue
            kind=message.get('type')
            if kind=='reset':
                stream.reset();estimate=stream.last
            elif kind=='telemetry':
                observation,reason=real_observation(message.get('packet'))
                estimate=stream.observe(observation,reason)
            else:
                estimate=stream.observe(None,'不支持的重心估算消息')
            await ws.send_json({'type':'estimate','estimate':estimate})
    except (WebSocketDisconnect,ValueError,TypeError,RuntimeError):
        pass


@app.post('/api/shutdown')
def shutdown():
    if firmware_builder.status()['status']=='running':raise HTTPException(400,'ESP32 固件编译中，请等待编译完成。')
    if recorder.status()['status']=='recording':raise HTTPException(400,'真实数据采集中，请先结束采集。')
    tuner.close();manager.close()
    server=getattr(app.state,'uvicorn_server',None)
    if server is not None:server.should_exit=True
    return {'ok':True}

class DragTarget(BaseModel):
    local:tuple[float,float,float]
    target:tuple[float,float,float]

@app.websocket('/api/simulation/drag/{run_id}')
async def drag_model(ws:WebSocket,run_id:str):
    if not allowed_local_origin(ws):
        await ws.close(code=1008)
        return
    await ws.accept()
    owner=id(ws)
    first=True
    try:
        while True:
            point=DragTarget.model_validate_json(await ws.receive_text())
            if not all(-5 <= v <= 5 for v in (*point.local,*point.target)):
                break
            manager.drag(run_id,owner,point.model_dump(),first)
            first=False
    except (WebSocketDisconnect,ValueError):
        pass
    finally:
        if not first:manager.drag(run_id,owner,None)

@app.websocket('/ws')
async def frames(ws:WebSocket):
    await ws.accept()
    try:
        while True:
            await ws.send_json(manager.poll());await asyncio.sleep(.04)
    except WebSocketDisconnect:pass

@app.get('/api/runs')
def runs():
    return [json.loads(p.read_text(encoding='utf-8')) for p in sorted((ROOT/'runs').glob('*/summary.json'),reverse=True) if not p.parent.name.startswith('.')][:100]

@app.get('/api/runs/{run_id}')
def run_detail(run_id:str):
    p=ROOT/'runs'/run_id
    if Path(run_id).name!=run_id or not (p/'summary.json').is_file():raise HTTPException(404,'未找到实验记录。')
    return {'summary':json.loads((p/'summary.json').read_text(encoding='utf-8')),
            'run':json.loads((p/'run.json').read_text(encoding='utf-8')),
            'telemetry':json.loads((p/'telemetry.json').read_text(encoding='utf-8'))}

@app.get('/api/runs/{run_id}/csv')
def csv_export(run_id:str):
    p=ROOT/'runs'/run_id/'telemetry.csv'
    if Path(run_id).name!=run_id or not p.is_file():raise HTTPException(404,'该实验没有可导出的采样数据。')
    return FileResponse(p,media_type='text/csv',filename=f'tvc-{run_id}.csv')

@app.get('/device-console/{asset}')
def device_console(asset:str):
    if asset=='native-control.mjs':
        text=wrap_error(lambda:native_control())
    elif asset in ('protocol.mjs','preview.mjs','reachable-settings.mjs'):
        text=wrap_error(lambda:console_asset(asset))
    else:raise HTTPException(404,'未找到控制代码。')
    return Response(text,media_type='application/javascript',headers={'Cache-Control':'no-store','X-Content-Type-Options':'nosniff'})

app.mount('/meshes',StaticFiles(directory=ROOT/'meshes'),name='meshes')
DIST=ROOT/'frontend/dist'
if DIST.is_dir():app.mount('/',StaticFiles(directory=DIST,html=True),name='studio')
