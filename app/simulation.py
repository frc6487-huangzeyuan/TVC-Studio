"""MuJoCo 1000Hz 物理 + 原生 C++ 飞控。每个实验在独立进程中运行。"""
import csv,ctypes as ct,json,math,multiprocessing as mp,queue,time,traceback,uuid,threading,functools
from collections import deque
from pathlib import Path
import mujoco
import numpy as np
from pydantic import BaseModel,Field,ConfigDict,model_validator
from typing import Annotated,Literal

ROOT=Path(__file__).resolve().parents[1]
META=json.loads((ROOT/'reports/model_metadata.json').read_text(encoding='utf-8'))
HARDWARE=json.loads((ROOT/'mjcf/hardware_masses.json').read_text(encoding='utf-8'))
NAMES=['base','outer_frame','rocket_body','azimuth_stage','thrust_unit']

class ThrustPoint(BaseModel):
    model_config=ConfigDict(extra='forbid',allow_inf_nan=False)
    rpm:float=Field(ge=0,le=200000)
    thrust_n:float=Field(ge=0,le=100)

Moment=Annotated[float,Field(gt=0,le=100)]
Offset=Annotated[float,Field(ge=-200,le=200)]
class BodyOverride(BaseModel):
    model_config=ConfigDict(extra='forbid',allow_inf_nan=False)
    mass_kg:float|None=Field(None,ge=.001,le=100)
    # 主轴沿用 CAD 惯性坐标系，不把主惯量误标为机体 X/Y/Z 惯量。
    inertia_kg_m2:tuple[Moment,Moment,Moment]|None=None
    cg_offset_mm:tuple[Offset,Offset,Offset]=(0,0,0)

    @model_validator(mode='after')
    def valid_inertia(self):
        if self.inertia_kg_m2 and 2*max(self.inertia_kg_m2)>=sum(self.inertia_kg_m2):
            raise ValueError('主惯量必须满足任意两项之和大于第三项。')
        return self

class HardwareMasses(BaseModel):
    model_config=ConfigDict(extra='forbid',allow_inf_nan=False)
    motor:float|None=Field(None,ge=1,le=5000,description='X2212 无刷电机本体质量（克）')
    pitch_servo:float|None=Field(None,ge=1,le=5000,description='双轴俯仰舵机导入总成质量（克）')
    azimuth_servo:float|None=Field(None,ge=1,le=5000,description='方位单轴舵机质量（克）')
    cg_servo:float|None=Field(None,ge=1,le=5000,description='配重单轴舵机质量（克）')

class Experiment(BaseModel):
    model_config=ConfigDict(extra='forbid',allow_inf_nan=False)

    @model_validator(mode='before')
    @classmethod
    def ignore_removed_preposition(cls, values):
        if isinstance(values,dict) and 'auto_prepare_servos' in values:
            return {key:value for key,value in values.items() if key!='auto_prepare_servos'}
        return values

    duration_s:float=Field(20,ge=1,le=180)
    initial_x_deg:float=Field(5,ge=-30,le=30)
    initial_y_deg:float=Field(0,ge=-30,le=30)
    initial_azimuth_deg:float=Field(180,ge=0,le=360)
    initial_elevation_deg:float=Field(135,ge=85,le=185)
    control_law:Literal['pid','model']='pid'
    model_accel_limit_dps2:float=Field(20,ge=3,le=300)
    kp_x:float=Field(.6,ge=0,le=10);ki_x:float=Field(0,ge=0,le=2);kd_x:float=Field(.03,ge=0,le=2)
    kp_y:float=Field(.6,ge=0,le=10);ki_y:float=Field(0,ge=0,le=2);kd_y:float=Field(.03,ge=0,le=2)
    trim_x_deg:float=Field(0,ge=-25,le=25);trim_y_deg:float=Field(0,ge=-25,le=25)
    target_x_deg:float=Field(0,ge=-10,le=10,description='完整固件 SIL 角度 PID 的机体 X 目标倾角')
    target_y_deg:float=Field(0,ge=-10,le=10,description='完整固件 SIL 角度 PID 的机体 Y 目标倾角')
    cg_compensation_enabled:bool=False
    cg_comp_gain:float=Field(.2,gt=0,le=10)
    cg_comp_limit_deg:float=Field(4,gt=0,le=15)
    cg_comp_deadband_deg:float=Field(.8,ge=0,le=15)
    cg_comp_leak_per_s:float=Field(.05,ge=0,le=10)
    cg_comp_rate_limit_dps:float=Field(.5,gt=0,le=10)
    correction_limit_deg:float=Field(15,ge=1,le=50)
    slew_us:float=Field(3,ge=1,le=100)
    throttle_pct:float=Field(55,ge=0,le=100)
    throttle_mode:Literal['fixed','tilt_rate']='fixed'
    throttle_tilt_gain:float=Field(.1,ge=0,le=5)
    throttle_rate_gain:float=Field(.02,ge=0,le=5)
    throttle_max_pct:float=Field(100,gt=0,le=100)
    throttle_deadband_deg:float=Field(2,ge=0,le=30)
    throttle_ramp_pct_s:float=Field(100,ge=1,le=100)
    max_thrust_n:float=Field(12,ge=0,le=100)
    motor_tau_s:float=Field(.08,ge=.005,le=2)
    servo_tau_s:float=Field(.06,ge=.005,le=1)
    servo_torque_nm:float=Field(1.5,ge=.01,le=10)
    servo_speed_deg_s:float=Field(180,ge=1,le=720)
    bearing_damping:float=Field(.01,ge=0,le=1)
    mass_scale:float=Field(1,ge=.1,le=5)
    cg_offset_mm:float=Field(0,ge=-100,le=100)
    thrust_mode:Literal['quadratic','rpm_curve']='quadratic'
    max_rpm:float=Field(20000,ge=100,le=200000)
    thrust_curve:list[ThrustPoint]=Field(default_factory=lambda:[ThrustPoint(rpm=r,thrust_n=f) for r,f in [(0,0),(5000,.75),(10000,3),(15000,6.75),(20000,12)]],min_length=2,max_length=16)
    body_overrides:dict[Literal['outer_frame','rocket_body','azimuth_stage','thrust_unit'],BodyOverride]=Field(default_factory=dict)
    hardware_masses_g:HardwareMasses=Field(default_factory=HardwareMasses)
    gyro_noise_dps:float=Field(.03,ge=0,le=5)
    accel_noise_g:float=Field(.003,ge=0,le=.2)
    latency_ms:float=Field(5,ge=0,le=300)
    drop_pct:float=Field(0,ge=0,le=80)
    imu_height_mm:float=Field(0,ge=-200,le=200)
    azimuth_trim_deg:float=Field(0,ge=-180,le=180)
    neural_policy_id:str|None=None
    use_truth:bool=False
    realtime:bool=True
    seed:int=Field(42,ge=0,le=2**31-1)

    @model_validator(mode='after')
    def valid_curve(self):
        if self.throttle_mode=='tilt_rate' and self.throttle_pct>self.throttle_max_pct:
            raise ValueError('基础油门不能超过自动油门上限。')
        points=self.thrust_curve
        if points[0].rpm!=0 or points[0].thrust_n!=0:
            raise ValueError('推力曲线必须从 0 RPM、0 N 开始。')
        if any(b.rpm<=a.rpm or b.thrust_n<a.thrust_n for a,b in zip(points,points[1:])):
            raise ValueError('转速必须严格递增，推力不能递减。')
        if self.thrust_mode=='rpm_curve' and points[-1].rpm<self.max_rpm:
            raise ValueError('推力曲线必须覆盖最高转速。')
        if self.cg_comp_deadband_deg>self.cg_comp_limit_deg:
            raise ValueError('补偿死区不能大于补偿幅值上限。')
        if self.target_active and self.control_law!='pid':
            raise ValueError('指定目标倾角仅支持角度 PID，模型换算模式请将目标设为零。')
        if self.target_active and self.neural_policy_id:
            raise ValueError('指定目标倾角仅支持基础角度 PID，不支持神经网络策略。')
        return self

    @property
    def target_active(self):
        return abs(self.target_x_deg)>1e-12 or abs(self.target_y_deg)>1e-12

def cg_compensation_fields(cfg):
    """飞控 compensation_config 请求体；只使用选项，不读取配重或真值。"""
    if cfg.control_law!='pid':
        return None
    if not cfg.cg_compensation_enabled:
        return None
    return {'enabled':True,'gain':cfg.cg_comp_gain,'limit_deg':cfg.cg_comp_limit_deg,
            'deadband_deg':cfg.cg_comp_deadband_deg,
            'leak_per_s':cfg.cg_comp_leak_per_s,'rate_limit_dps':cfg.cg_comp_rate_limit_dps}

def thrust_at_rpm(cfg,rpm):
    return float(np.interp(rpm,[p.rpm for p in cfg.thrust_curve],[p.thrust_n for p in cfg.thrust_curve]))

class NativeConfig(ct.Structure):
    _fields_=[('kp',ct.c_double*2),('ki',ct.c_double*2),('kd',ct.c_double*2),
      ('integral_limit',ct.c_double),('derivative_filter',ct.c_double),('correction_limit',ct.c_double),
      ('sign',ct.c_double*2),('azimuth_zero',ct.c_double),('slew_us',ct.c_double),
      ('max_gap_us',ct.c_double),('throttle_pct',ct.c_double),('use_truth',ct.c_double)]
class NativeInput(ct.Structure):
    _fields_=[('time_us',ct.c_double),('dt',ct.c_double),('gyro_dps',ct.c_double*3),
              ('accel_g',ct.c_double*3),('truth_rotation',ct.c_double*9),('sample_age_s',ct.c_double)]
class NativeOutput(ct.Structure):
    _fields_=[('pwm_us',ct.c_double*2),('throttle_pct',ct.c_double),('estimated_lean_deg',ct.c_double*2),
              ('pid',ct.c_double*6),('limited',ct.c_double),('status',ct.c_double)]

def initial_pwm(cfg):
    return [math.floor(500+cfg.initial_azimuth_deg*2000/360+.5),
            math.floor(500+cfg.initial_elevation_deg*2000/270+.5)]

def load_native(dll,cfg,start_pwm=None):
    lib=ct.CDLL(dll)
    lib.sim_abi_version.restype=ct.c_int
    if lib.sim_abi_version()!=1:raise RuntimeError('控制器接口版本不匹配，需要 sim_api v1。')
    lib.sim_reset.argtypes=[ct.POINTER(NativeConfig)];lib.sim_reset.restype=None
    lib.sim_sample.argtypes=[ct.POINTER(NativeInput)];lib.sim_sample.restype=ct.c_int
    lib.sim_step.argtypes=[ct.POINTER(NativeInput),ct.POINTER(NativeOutput)];lib.sim_step.restype=ct.c_int
    c=NativeConfig((cfg.kp_x,cfg.kp_y),(cfg.ki_x,cfg.ki_y),(cfg.kd_x,cfg.kd_y),
                   3,.03,cfg.correction_limit_deg,(1,1),180,cfg.slew_us,50000,cfg.throttle_pct,int(cfg.use_truth))
    lib.sim_reset(ct.byref(c))
    if cfg.control_law=='model':
        from .model_control import model_compensation
        if not hasattr(lib,'sim_set_model'):
            raise RuntimeError('当前 C++ 控制器不支持模型换算，请编译更新后的 TVC 飞控源码。')
        model=model_compensation(cfg)
        values=(ct.c_double*11)(*model['bias'],*np.array(model['gravity']).ravel(),
                                *np.array(model['inverse']).ravel(),model['acceleration_limit'])
        lib.sim_set_model.argtypes=[ct.POINTER(ct.c_double)];lib.sim_set_model.restype=ct.c_int
        if lib.sim_set_model(values):raise RuntimeError('C++ 控制器拒绝模型换算参数。')
    # 可选 v1 扩展：同步原控制器的已发送 PWM，绝不以复位中位冒充真实初始位置。
    pwm=start_pwm if start_pwm is not None else initial_pwm(cfg)
    if hasattr(lib,'sim_set_initial_pwm'):
        lib.sim_set_initial_pwm.argtypes=[ct.c_double,ct.c_double];lib.sim_set_initial_pwm.restype=None
        lib.sim_set_initial_pwm(*pwm)
    elif tuple(pwm)!=(1500,1500):
        raise RuntimeError('此控制器未支持初始舵机位置。请重新编译 TVC 适配器，或使用 180° / 135° 中位。')
    return lib

def _inertia_tensor(model,i):
    axes=np.empty(9)
    mujoco.mju_quat2Mat(axes,model.body_iquat[i])
    axes=axes.reshape(3,3)
    return axes@np.diag(model.body_inertia[i])@axes.T

def _set_inertia_tensor(model,i,tensor):
    values,axes=np.linalg.eigh(tensor)
    if np.linalg.det(axes)<0:axes[:,0]*=-1
    quaternion=np.empty(4)
    mujoco.mju_mat2Quat(quaternion,axes.ravel())
    model.body_iquat[i]=quaternion
    model.body_inertia[i]=values

def _shift(v):
    return float(np.dot(v,v))*np.eye(3)-np.outer(v,v)

def _apply_hardware_masses(model,overrides,mass_scale):
    scales={}
    configured=overrides.model_dump()
    for group in HARDWARE['groups']:
        grams=configured.get(group['key'])
        if grams is not None and abs(grams/1000-group['default_mass_kg'])>1e-12:
            scales[group['key']]=grams/1000/group['default_mass_kg']
    for body in ['rocket_body','azimuth_stage','thrust_unit']:
        changes=[]
        for group in HARDWARE['groups']:
            scale=scales.get(group['key'])
            if scale is None:continue
            for part in group['components']:
                if part['body']!=body:continue
                changes.append((np.asarray(part['com_m'],dtype=float),
                                part['mass_kg']*(scale-1),
                                scale*np.asarray(part['inertia_kg_m2'],dtype=float)))
        i=model.body(body).id
        mass=float(model.body_mass[i]);com=model.body_ipos[i].copy();inertia=_inertia_tensor(model,i)
        if changes:
            new_mass=mass+sum(change[1] for change in changes)
            if new_mass<=0:raise ValueError('硬件零件质量替换后刚体质量必须大于零。')
            new_com=(mass*com+sum(change[1]*change[0] for change in changes))/new_mass
            new_inertia=inertia+mass*_shift(com-new_com)
            for part_com,delta_mass,delta_inertia in changes:
                new_inertia+=delta_mass*_shift(part_com-new_com)+delta_inertia
            model.body_mass[i]=new_mass;model.body_ipos[i]=new_com
            _set_inertia_tensor(model,i,new_inertia)
        if mass_scale!=1:
            model.body_mass[i]*=mass_scale;model.body_inertia[i]*=mass_scale

def make_model(cfg):
    model=mujoco.MjModel.from_xml_path(str(ROOT/'mjcf/tvc_bench.xml'));data=mujoco.MjData(model)
    model.opt.timestep=.001;model.dof_damping[:2]=cfg.bearing_damping
    _apply_hardware_masses(model,cfg.hardware_masses_g,cfg.mass_scale)
    model.body_ipos[model.body('rocket_body').id]+=np.array(META['body_z_in_link'])*cfg.cg_offset_mm/1000
    site=model.site('body_reference').id
    model.site_pos[site]+=np.array(META['body_z_in_link'])*cfg.imu_height_mm/1000
    mujoco.mj_forward(model,data)
    # 把 CAD 保存的方位角转成“正俯仰时推力朝机体 -X”的仿真安装零位。
    # 这是可调的仿真外参，仍须在上实物前核对机械方向。
    r=data.site_xmat[site].reshape(3,3)
    el_axis=data.xaxis[model.joint('tvc_elevation').id]
    direction=data.xmat[model.body('thrust_unit').id].reshape(3,3)@META['thrust_direction_in_link']
    derivative=r.T@np.cross(el_axis,direction)
    trim=(math.pi-math.atan2(derivative[1],derivative[0])+math.pi)%(2*math.pi)-math.pi
    trim+=math.radians(cfg.azimuth_trim_deg)
    model.jnt_range[2]=[-math.pi+trim,math.pi+trim]
    data.qpos[2]=trim
    # 偏移量统一按零位机体系 XYZ 给定，再转换到各刚体局部坐标。
    mujoco.mj_forward(model,data)
    reference=data.site_xmat[model.site('body_reference').id].reshape(3,3).copy()
    for name,override in cfg.body_overrides.items():
        i=model.body(name).id
        if override.mass_kg is not None:
            ratio=override.mass_kg/model.body_mass[i]
            model.body_mass[i]=override.mass_kg;model.body_inertia[i]*=ratio
        if override.inertia_kg_m2 is not None:model.body_inertia[i]=override.inertia_kg_m2
        rotation=data.xmat[i].reshape(3,3)
        model.body_ipos[i]+=rotation.T@reference@np.array(override.cg_offset_mm)/1000
    mujoco.mj_setConst(model,data)
    data.qpos[2]=trim+math.radians(cfg.initial_azimuth_deg-180)
    data.qpos[3]=math.radians(cfg.initial_elevation_deg-135)
    # 以机体 X/Y 倾斜为初始条件，而不是把两条轴承转角直接当成机体倾角。
    # 当前 CAD 零位机体 XY 与世界 XY 相反；两轴同时偏转时还需补偿 cos(Y)。
    data.qpos[0]=math.atan(math.tan(math.radians(cfg.initial_x_deg))*math.cos(math.radians(cfg.initial_y_deg)))
    data.qpos[1]=math.radians(cfg.initial_y_deg)
    mujoco.mj_forward(model,data);return model,data,trim

def poses(model,data):
    return [{'name':name,'position':data.xpos[model.body(name).id].tolist(),
             'quaternion':data.xquat[model.body(name).id].tolist()} for name in NAMES]

def device_model():
    """Upright bench geometry for telemetry-driven rendering, without physics steps."""
    model,data,_=make_model(Experiment(initial_x_deg=0))
    bodies=[]
    for name in NAMES:
        i=model.body(name).id
        parent=model.body_parentid[i]
        parent_rotation=data.xmat[parent].reshape(3,3)
        local_rotation=parent_rotation.T@data.xmat[i].reshape(3,3)
        joint=model.body_jntadr[i]
        hinge=model.body_jntnum[i] and model.jnt_type[joint]==mujoco.mjtJoint.mjJNT_HINGE
        quaternion=np.empty(4)
        mujoco.mju_mat2Quat(quaternion,local_rotation.ravel())
        bodies.append({'name':name,'parent':model.body(parent).name if parent else None,
                       'position':(parent_rotation.T@(data.xpos[i]-data.xpos[parent])).tolist(),
                       'quaternion':quaternion.tolist(),
                       'axis':model.jnt_axis[joint].tolist() if hinge else None})
    return bodies

def parameter_preview(cfg):
    """与实验共用 make_model；预览不改当前运行、设置或源模型。"""
    model,data,_=make_model(cfg);site=model.site('body_reference').id
    rotation=data.site_xmat[site].reshape(3,3);origin=data.site_xpos[site]
    bodies=[]
    for name in NAMES[1:]:
        i=model.body(name).id;quat=np.zeros(4)
        mujoco.mju_mat2Quat(quat,data.ximat[i])
        bodies.append({'name':name,'mass_kg':float(model.body_mass[i]),
          'inertia_kg_m2':model.body_inertia[i].tolist(),'com_world':data.xipos[i].tolist(),
          'com_body_mm':(rotation.T@(data.xipos[i]-origin)*1000).tolist(),
          'inertia_quaternion':quat.tolist()})
    mass=sum(b['mass_kg'] for b in bodies)
    com=sum(b['mass_kg']*np.array(b['com_world']) for b in bodies)/mass
    return {'bodies':bodies,'total_mass_kg':mass,'com_world':com.tolist(),
      'com_body_mm':(rotation.T@(com-origin)*1000).tolist(),
      'hardware':[{'key':group['key'],'label':group['label'],'default_mass_g':group['default_mass_kg']*1000,
                    'component_count':len(group['components']),
                    'bodies':sorted({part['body'] for part in group['components']})}
                   for group in HARDWARE['groups']],
      'frame':{'pose':poses(model,data),'thrust':0},
      'curve':[{'rpm':float(r),'thrust_n':thrust_at_rpm(cfg,r) if cfg.thrust_mode=='rpm_curve' else cfg.max_thrust_n*(r/cfg.max_rpm)**2} for r in np.linspace(0,cfg.max_rpm,81)]}

def lean_from_up(up):
    return np.degrees([math.atan2(-up[0],up[2]),math.atan2(-up[1],up[2])])

def lean(r):return lean_from_up(r[2])

def idle_packet():
    m,d,_=make_model(Experiment(initial_x_deg=0))
    return {'kind':'frame','status':'ready','time':0,'pose':poses(m,d),'x':0,'y':0,'est_x':0,'est_y':0,
            'target_x':0.,'target_y':0.,'target_error_x':0.,'target_error_y':0.,'target_error_tilt':0.,
            'pwm':[1500,1500],'servo_deg':[180,135],'thrust':0,'throttle':0,'pid':[0]*6,
            'limited':False,'age_ms':0,'rtf':0,'samples':0,'gyro':[0,0,0],'accel':[0,0,1]}

def write_csv(folder,history):
    columns={'pwm':['azimuth_pwm_us','elevation_pwm_us'],
             'command_us':['azimuth_command_us','elevation_command_us'],
             'comp_estimate_deg':['comp_estimate_x_deg','comp_estimate_y_deg'],
             'servo_deg':['azimuth_deg','elevation_deg'],
             'pid':['p_x','i_x','d_x','p_y','i_y','d_y'],
             'gyro':['gyro_x_dps','gyro_y_dps','gyro_z_dps'],
             'accel':['accel_x_g','accel_y_g','accel_z_g'],
             'thrust_origin':['thrust_origin_x_m','thrust_origin_y_m','thrust_origin_z_m'],
             'thrust_direction':['thrust_dir_x','thrust_dir_y','thrust_dir_z']}
    rows=[]
    for p in history:
        row={}
        for k,v in p.items():
            if k=='elevation_bus' and isinstance(v,dict):
                row['elevation_bus_enabled']=v.get('enabled')
                row['elevation_command_deg']=v.get('angle_deg')
                row['elevation_position']=v.get('position')
                row['elevation_move_ms']=v.get('move_ms')
            elif k in columns:row.update(zip(columns[k],v))
            elif k=='cg_estimate' and isinstance(v,dict):
                row['cg_x_mm']=v.get('x_mm');row['cg_y_mm']=v.get('y_mm')
                row['cg_valid']=v.get('valid');row['cg_frozen']=v.get('frozen')
                row['cg_state']=v.get('state');row['cg_reason']=v.get('reason')
            elif k!='pose':row[k]=v
        rows.append(row)
    fields=list(dict.fromkeys(key for row in rows for key in row)) or ['time']
    with (folder/'telemetry.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields,restval='');writer.writeheader();writer.writerows(rows)

class PreparationStopped(Exception):pass

def target_episode_metrics(history,target_x=0.0,target_y=0.0):
    """实际倾角与相对目标误差分别统计；零目标时主指标保持历史口径。"""
    target_active=abs(target_x)>1e-12 or abs(target_y)>1e-12
    actual=[]
    error=[]
    for p in history:
        actual_value=p.get('tilt',math.hypot(p.get('x',0),p.get('y',0)))
        actual.append(actual_value)
        error.append(math.hypot(p.get('x',0)-target_x,p.get('y',0)-target_y) if target_active else actual_value)
    actual=np.asarray(actual,dtype=float);error=np.asarray(error,dtype=float)
    settled=None
    for i in range(max(0,len(error)-25)):
        if np.max(error[i:])<2 and (len(error)-i)>=25:settled=history[i]['time'];break
    tail=history[-1] if history else {}
    return {
        'peak_tilt_deg':float(error.max()) if len(error) else None,
        'rms_tilt_deg':float(np.sqrt(np.mean(error**2))) if len(error) else None,
        'final_tilt_deg':float(error[-1]) if len(error) else None,'settling_time_s':settled,
        'actual_peak_tilt_deg':float(actual.max()) if len(actual) else None,
        'actual_rms_tilt_deg':float(np.sqrt(np.mean(actual**2))) if len(actual) else None,
        'actual_final_tilt_deg':float(actual[-1]) if len(actual) else None,
        'target_x_deg':float(target_x),'target_y_deg':float(target_y),'target_active':target_active,
        'error_metrics_relative_to_target':target_active,
        'peak_target_error_deg':float(error.max()) if len(error) else None,
        'rms_target_error_deg':float(np.sqrt(np.mean(error**2))) if len(error) else None,
        'final_target_error_deg':float(error[-1]) if len(error) else None,
        'final_target_error_x_deg':tail.get('target_error_x'),'final_target_error_y_deg':tail.get('target_error_y'),
    }

def run_experiment(config,build,run_id,outbox,commands,record=True,scheduled_disturbances=None,capture_pose=False):
    steps = experiment_steps(config,build,run_id,outbox,commands,record,scheduled_disturbances,capture_pose)
    try:
        next(steps)
    except StopIteration as done:
        return done.value
    finally:
        steps.close()
    raise RuntimeError('内部错误：普通仿真不应请求训练动作。')


def experiment_steps(config,build,run_id,outbox,commands,record=True,scheduled_disturbances=None,
                     capture_pose=False,action_mode=None,stop_tilt_deg=None):
    folder=ROOT/'runs'/run_id
    if record:folder.mkdir(exist_ok=True)
    cfg=Experiment(**config);started=time.time();history=[];reason='completed';message='实验完成';preparation=None
    sil=None
    from .cg_runtime import CgObservationStream,normalize_result,sil_observation,unavailable
    cg_stream=CgObservationStream()
    policy=None
    last_policy_frame=None
    try:
        if cfg.target_active:
            if build.get('adapter')!='tvc-sil':
                raise ValueError('指定目标倾角仅支持完整飞控 SIL 的角度 PID；自定义/原生控制器请将目标设为零。')
            if action_mode:
                raise ValueError('指定目标倾角不支持神经网络/动作策略训练，请将目标设为零。')
        if cfg.neural_policy_id or action_mode:
            from .neural_policy import Policy, command, observation, read_policy
            if build.get('adapter')!='tvc-sil' or cfg.use_truth:
                raise ValueError('神经网络实验需要完整飞控 SIL 和模拟 IMU。')
            if cfg.neural_policy_id:
                policy=Policy(read_policy(cfg.neural_policy_id,cfg,build))
            previous=None
            active_mode=policy.mode if policy else action_mode
            if stop_tilt_deg is None:stop_tilt_deg=65

            def policy_frame():
                tilt=math.degrees(math.acos(float(np.clip(data.site_xmat[site][8],-1,1))))
                return {'observation':observation(out,measured_gyro,previous),'tilt_deg':tilt,
                        'rate_dps':float(np.linalg.norm(measured_gyro[:2])), 'applied':previous.copy(),
                        'time_s':float(data.time)}
        if cfg.throttle_mode=='tilt_rate' and build.get('adapter')!='tvc-sil':
            raise ValueError('倾角与角速度自动油门需要使用真实飞控 SIL。')
        model,data,trim=make_model(cfg);prepared_pwm=initial_pwm(cfg)
        if build.get('adapter')=='tvc-sil':
            from .sil_plant import SILPlant
            if cfg.use_truth:raise ValueError('完整飞控 SIL 只接受原始 IMU 数据，不能使用真实姿态直通。')
            sil=SILPlant(build);preparation=sil.prepare(cfg,model,data,trim,outbox,commands,run_id)
            prepared_pwm=sil.command_us() or sil.latest.get('pwm_us',initial_pwm(cfg))[:2]
        else:lib=load_native(build['dll'],cfg,prepared_pwm)
        site=model.site('body_reference').id;thrust_body=model.body('thrust_unit').id
        thrust_site=model.site('thrust_point').id;rocket=model.body('rocket_body').id
        rng=np.random.default_rng(cfg.seed);pending=deque();last_sample_t=0.;samples=0
        measured_gyro=np.zeros(3);measured_accel=data.sensordata[3:6].copy()/9.80665
        inp=NativeInput();out=NativeOutput();out.pwm_us[:]=prepared_pwm;out.throttle_pct=cfg.throttle_pct
        def fill_input(dt):
            inp.time_us=1_000_000+data.time*1e6;inp.dt=dt
            inp.gyro_dps[:]=measured_gyro;inp.accel_g[:]=measured_accel
            inp.truth_rotation[:]=data.site_xmat[site];inp.sample_age_s=max(0,data.time-last_sample_t)
        fill_input(.005)
        if sil is None and lib.sim_sample(ct.byref(inp)):raise RuntimeError('姿态估计初始化失败，请检查控制器输入单位。')
        step_once=False;tick=0;force=0.;rpm=0.;paused=False;pause_wall=0.;start_wall=time.perf_counter();push_until=-1.;push=np.zeros(3)
        drag=None
        drag_jac=np.empty((3,model.nv))
        while data.time<cfg.duration_s-1e-9:
            while True:
                try:cmd=commands.get_nowait()
                except queue.Empty:break
                if cmd['action']=='stop':reason='stopped';message='实验已停止';break
                if cmd['action']=='drag':
                    if cmd['point'] is None:
                        if drag and drag['owner']==cmd['owner']:drag=None
                    elif cmd['first'] or (drag and drag['owner']==cmd['owner']):
                        drag=cmd
                        if cmd['first'] and paused:cmd['action']='resume'
                if cmd['action']=='pause' and not paused:
                    drag=None
                    paused=True;pause_wall=time.perf_counter()
                if cmd['action'] in ('resume','step') and paused:
                    start_wall+=time.perf_counter()-pause_wall
                    paused=False
                    step_once=cmd['action']=='step'
                if cmd['action']=='disturb':
                    push=np.array([cmd.get('x',0),cmd.get('y',.15),0.]);push_until=data.time+.15
            if reason=='stopped':break
            if paused:
                outbox.put({'kind':'status','status':'paused'});time.sleep(.05);continue
            r=data.site_xmat[site].reshape(3,3)
            if tick%5==0:
                if rng.random()>=cfg.drop_pct/100:
                    pending.append((data.time+cfg.latency_ms/1000,data.time,
                      np.degrees(data.sensordata[:3])+rng.normal(0,cfg.gyro_noise_dps,3),
                      data.sensordata[3:6]/9.80665+rng.normal(0,cfg.accel_noise_g,3)))
            while pending and pending[0][0]<=data.time+1e-10:
                _,st,measured_gyro,measured_accel=pending.popleft()
                dt=max(.0001,st-last_sample_t);last_sample_t=st;fill_input(dt)
                if sil is not None:sil.sample(measured_accel,measured_gyro)
                elif lib.sim_sample(ct.byref(inp)):raise RuntimeError('原生姿态估计拒绝样本（sim_sample）。检查采样间隔或控制器返回值。')
                samples+=1
            if sil is not None:
                sil.tick();sil.output(out)
                command_us=sil.command_us()
                if command_us is not None:command_pwm=np.asarray(command_us,dtype=float)
            else:
                command_pwm=np.asarray(out.pwm_us,dtype=float)
            if sil is None and data.time-last_sample_t>2:raise RuntimeError('IMU 连续 2 秒无有效数据，已停止本次实验。')
            if sil is None and tick%10==0:
                fill_input(.01)
                code=lib.sim_step(ct.byref(inp),ct.byref(out))
                if code:raise RuntimeError(f'原生控制器返回错误 {code}（sim_step）。')
                if not np.isfinite(np.ctypeslib.as_array(ct.cast(ct.pointer(out),ct.POINTER(ct.c_double)),shape=(13,))).all():
                    raise RuntimeError('控制器输出出现 NaN/Inf，已停止实验。')
                if not (500<=out.pwm_us[0]<=2500 and 1130<=out.pwm_us[1]<=1870 and 0<=out.throttle_pct<=100):
                    raise RuntimeError('控制器输出超出舵机／油门范围，已停止实验。')
            if policy or action_mode:
                base=np.array([*command_pwm,out.throttle_pct])
                if previous is None:previous=base.copy()
                ready=(sil.latest['world_ready'] and sil.latest['servo_enabled'] and sil.latest['auto_enabled'] and
                       sil.latest['esc_armed'] and sil.latest['sample_age_us']<=50000)
                if tick%10==0:
                    last_policy_frame=policy_frame()
                    action=policy(last_policy_frame['observation']) if policy else (yield last_policy_frame)
                    if active_mode=='baseline' or not ready:
                        previous=base
                        neural_limited=False
                    else:
                        previous,neural_limited=command(cfg,base,previous,action,active_mode,
                                                        sil.latest['firmware_config']['slew_us'], last_policy_frame['observation'])
                if active_mode!='baseline' and ready:
                    command_pwm=np.asarray(previous[:2],dtype=float)
                    out.throttle_pct=previous[2]
                    out.limited=bool(out.limited) or neural_limited
                elif not ready:
                    previous=base
            policy_override=bool((policy or action_mode) and active_mode!='baseline' and ready)
            if sil is not None:
                mapped=sil.model_target(trim,command_pwm if policy_override else None)
                target=data.qpos[2:4].copy() if mapped is None else mapped
            else:
                target=np.array([(command_pwm[0]-1500)*math.pi/1000+trim,
                                 (command_pwm[1]-1500)*math.radians(270)/2000])
            desired_rate=np.clip((target-data.qpos[2:4])/cfg.servo_tau_s,
                                 -math.radians(cfg.servo_speed_deg_s),math.radians(cfg.servo_speed_deg_s))
            data.qfrc_applied[:]=0
            data.qfrc_applied[2:4]=np.clip(.08*(desired_rate-data.qvel[2:4]),-cfg.servo_torque_nm,cfg.servo_torque_nm)
            response=1-math.exp(-.001/cfg.motor_tau_s)
            rpm+=(cfg.max_rpm*out.throttle_pct/100-rpm)*response
            if cfg.thrust_mode=='rpm_curve':force=thrust_at_rpm(cfg,rpm)
            else:
                requested=cfg.max_thrust_n*(out.throttle_pct/100)**2
                force+=(requested-force)*response
            thrust_dir=data.xmat[thrust_body].reshape(3,3)@META['thrust_direction_in_link']
            mujoco.mj_applyFT(model,data,force*thrust_dir,np.zeros(3),data.site_xpos[thrust_site],thrust_body,data.qfrc_applied)
            # 鼠标和箭体抓取点之间的虚拟弹簧。位置单位 m，速度 m/s，力 N。
            if drag and time.monotonic()-drag['sent']>.5:
                drag=None
            if drag:
                point=drag['point']
                grip=data.xpos[rocket]+data.xmat[rocket].reshape(3,3)@point['local']
                mujoco.mj_jac(model,data,drag_jac,None,grip,rocket)
                pull=60*(point['target']-grip)-8*(drag_jac@data.qvel)
                pull/=max(1.,np.linalg.norm(pull)/5.)
                data.qfrc_applied[:]+=drag_jac.T@pull
            if data.time<push_until:
                mujoco.mj_applyFT(model,data,np.zeros(3),r@push,data.xpos[rocket],rocket,data.qfrc_applied)
            # 离线训练和对比可按时间施加机体系力矩；仍由同一 MuJoCo 模型计算。
            for disturbance in scheduled_disturbances or ():
                if disturbance['start_s']<=data.time<disturbance['start_s']+disturbance['duration_s']:
                    torque=np.array([disturbance['x_nm'],disturbance['y_nm'],0.])
                    mujoco.mj_applyFT(model,data,np.zeros(3),r@torque,data.xpos[rocket],rocket,data.qfrc_applied)
            mujoco.mj_step(model,data);tick+=1
            if not np.isfinite(data.qpos).all() or abs(data.qpos[:2]).max()>math.pi:
                reason='failed';message='轴承转角超过 180°，结束本次姿态稳定测试。';break
            if stop_tilt_deg is not None and data.site_xmat[site][8]<math.cos(math.radians(stop_tilt_deg)):
                reason='failed';message='超过神经网络实验倾角阈值，结束仿真。';break
            if tick%20==0:
                truth=lean(data.site_xmat[site].reshape(3,3));elapsed=time.perf_counter()-start_wall
                actual_x,actual_y=float(truth[0]),float(truth[1])
                actual_tilt=math.degrees(math.acos(float(np.clip(data.site_xmat[site].reshape(3,3)[2,2],-1,1))))
                target_error_x=actual_x-cfg.target_x_deg;target_error_y=actual_y-cfg.target_y_deg
                target_error_tilt=math.hypot(target_error_x,target_error_y) if cfg.target_active else actual_tilt
                packet={'kind':'frame','run_id':run_id,'status':'running','time':round(data.time,6),'control_law':('model' if sil.latest['model_enabled'] else 'pid') if sil is not None else cfg.control_law,
                  'pose':poses(model,data),'x':actual_x,'y':actual_y,
                  'thrust_origin':data.site_xpos[thrust_site].tolist(),
                  'thrust_direction':(data.xmat[thrust_body].reshape(3,3)@META['thrust_direction_in_link']).tolist(),
                  'tilt':actual_tilt,
                  'target_x':cfg.target_x_deg,'target_y':cfg.target_y_deg,
                  'target_error_x':target_error_x,'target_error_y':target_error_y,
                  'target_error_tilt':target_error_tilt,
                  'est_x':out.estimated_lean_deg[0],'est_y':out.estimated_lean_deg[1],
                  'pwm':list(out.pwm_us),'servo_deg':[math.degrees(data.qpos[2]-trim)+180,math.degrees(data.qpos[3])+135],
                  'thrust':force,'rpm':rpm,'throttle':out.throttle_pct,'pid':list(out.pid),'limited':bool(out.limited),
                  'gyro':measured_gyro.tolist(),'accel':measured_accel.tolist(),
                  'samples':samples,'age_ms':(data.time-last_sample_t)*1000,
                  'rtf':data.time/max(elapsed,.001)}
                packet['command_us']=command_pwm.tolist()
                if sil is not None:
                    bus=sil.elevation_bus_state()
                    packet['elevation_bus']=bus
                    packet['elevation_command_deg']=bus['angle_deg'] if bus['enabled'] else None
                    packet['elevation_measured_deg']=sil.elevation_measured_deg(data.qpos[3])
                    comp=((sil.board.telemetry or {}).get('control') or {}).get('compensation')
                    if comp is None:
                        comp=(sil.latest.get('firmware_config') or {}).get('compensation')
                    if isinstance(comp,dict) and isinstance(comp.get('estimate_deg'),list) and len(comp['estimate_deg'])==2:
                        packet['compensation']=comp
                        packet['comp_estimate_deg']=comp['estimate_deg']
                if drag:packet['drag_force_n']=pull.tolist()
                if sil is not None:
                    packet['firmware_state']=sil.latest.copy()
                    estimated_up=sil.estimated_model_up()
                    if estimated_up is not None:
                        packet['est_x'],packet['est_y']=lean_from_up(estimated_up)
                    observation,cg_reason=sil_observation(packet,sil.latest)
                    packet['cg_estimate']=cg_stream.observe(observation,cg_reason)
                else:
                    packet['cg_estimate']=unavailable('水平等效重心估计需要完整飞控 SIL 的 IMU 与云台标定遥测')
                history.append(packet.copy() if capture_pose else {k:v for k,v in packet.items() if k!='pose'});outbox.put(packet)
                if step_once:
                    paused=True;step_once=False;pause_wall=time.perf_counter()
            if cfg.realtime:
                wait=start_wall+data.time-time.perf_counter()
                if wait>.0001:time.sleep(min(wait,.01))
    except PreparationStopped:
        reason='stopped';message='已停止飞控启动，实验未开始。'
    except Exception as exc:
        reason='error';message=str(exc)
        if record:(folder/'error.log').write_text(traceback.format_exc(),encoding='utf-8')
    tail=history[-1] if history else {}
    metrics=target_episode_metrics(history,cfg.target_x_deg,cfg.target_y_deg)
    if reason=='completed' and metrics['settling_time_s'] is None:
        message=('实验运行结束，但实际倾角未持续保持在目标 ±2° 内。' if cfg.target_active
                 else '实验运行结束，但姿态未持续稳定在 ±2° 内。')
    summary={'id':run_id,'status':reason,'message':message,'duration_s':tail.get('time',0),'sample_count':len(history),
      **metrics,
      'limited_pct':100*sum(p['limited'] for p in history)/len(history) if history else 0,
      'created_at':time.strftime('%Y-%m-%d %H:%M:%S',time.localtime(started)),
      'controller':build['fingerprint'],'scope':build['scope'],'mass_calibrated':False,'seed':cfg.seed,
      'cg_compensation_enabled':bool(cfg.cg_compensation_enabled),
      'cg_compensation_final':(((sil.latest.get('firmware_config') or {}).get('compensation')
          or ((sil.board.telemetry or {}).get('control') or {}).get('compensation'))
          if sil is not None else None),
      'cg_estimate_final':normalize_result(tail.get('cg_estimate')) if tail.get('cg_estimate') else None,
      'elevation_bus_final':tail.get('elevation_bus') if tail else None,
      'elevation_command_measured_final':({
          'command_deg':tail.get('elevation_command_deg'),
          'measured_deg':tail.get('elevation_measured_deg')}) if tail and tail.get('elevation_command_deg') is not None else None,
      'preparation':preparation,'control_law':('model' if sil.latest.get('model_enabled') else 'pid') if sil is not None else cfg.control_law,
      'model_compensation':None}
    if policy or action_mode:
        summary['neural_mode']=policy.mode if policy else action_mode
        if last_policy_frame is not None and reason!='error':
            final=policy_frame()
            final['observation']=final['observation'].tolist()
            final['applied']=final['applied'].tolist()
            summary['policy_final']=final
    if sil is not None:
        summary['fidelity']='source-level SIL; modeled HAL and deterministic cooperative scheduler; not cycle-exact or hardware validated'
        summary['firmware_final_state']=sil.board.observe()
        if record:(folder/'firmware_events.json').write_text(json.dumps(sil.board.events,ensure_ascii=False,indent=2),encoding='utf-8')
    if cfg.control_law=='model' and reason!='error':
        from .model_control import model_compensation
        summary['model_compensation']=model_compensation(cfg)
    if record:
        (folder/'run.json').write_text(json.dumps({'config':config,'build':build},ensure_ascii=False,indent=2),encoding='utf-8')
        (folder/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
        (folder/'telemetry.json').write_text(json.dumps(history,ensure_ascii=False),encoding='utf-8')
        write_csv(folder,history)
    outbox.put({'kind':'done','status':reason,'message':message,'summary':summary})
    return summary,history

def synchronized(fn):
    @functools.wraps(fn)
    def wrapper(self,*args,**kwargs):
        with self.lock:return fn(self,*args,**kwargs)
    return wrapper

class SimulationManager:
    def __init__(self):
        self.lock=threading.RLock();self.context=mp.get_context('spawn');self.process=None;self.latest=idle_packet();self.run_id=None
        self.outbox=None;self.commands=None;self.done=True;self.last_update=time.monotonic()
        self.capture=[];self.current_config=None;self.current_build=None
    @synchronized
    def start(self,cfg,build,capture_pose=False):
        self.poll()
        if self.process and self.process.is_alive():raise ValueError('请先停止当前实验。')
        self.run_id=time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:5]
        self.outbox=self.context.Queue();self.commands=self.context.Queue();self.done=False
        self.capture=[];self.current_config=cfg.model_dump();self.current_build=build
        self.latest=idle_packet()|{'status':'starting','run_id':self.run_id,'time':0};self.last_update=time.monotonic()
        self.process=self.context.Process(target=run_experiment,args=(cfg.model_dump(),build,self.run_id,self.outbox,self.commands),kwargs={"capture_pose":capture_pose},daemon=True)
        self.process.start();return {'run_id':self.run_id,'status':'starting'}
    @synchronized
    def poll(self):
        if self.outbox is not None:
            while True:
                try:p=self.outbox.get_nowait()
                except queue.Empty:break
                self.last_update=time.monotonic()
                if p['kind']=='frame':
                    self.latest=p;self.capture.append({k:v for k,v in p.items() if k!='pose'})
                elif p['kind']=='status':self.latest|={'status':p['status']}
                else:self.latest|=p;self.done=True
        if self.process and self.process.pid is not None and not self.done:
            if not self.process.is_alive():
                # 子进程先写 summary/telemetry，再退出；后台轮询可能恰好错过队列中的 done 消息。
                # 若完整结果已经落盘，就直接接管它，避免把成功实验误判为崩溃。
                folder=ROOT/'runs'/self.run_id
                saved=None
                try:
                    candidate=json.loads((folder/'summary.json').read_text(encoding='utf-8'))
                    if candidate.get('id')==self.run_id and candidate.get('status') in ('completed','failed','stopped','error'):
                        saved=candidate
                except (OSError,ValueError,TypeError):pass
                if saved is not None:
                    try:
                        disk=json.loads((folder/'telemetry.json').read_text(encoding='utf-8'))
                        frames=[p for p in disk if p.get('kind')=='frame' and p.get('status') not in ('starting','ready')]
                        if frames:self.capture=frames
                    except (OSError,ValueError,TypeError):pass
                    try:write_csv(folder,self.capture)
                    except OSError:pass
                    self.latest|={'kind':'done','run_id':self.run_id,'status':saved.get('status'),
                                  'message':saved.get('message'),'summary':saved}
                    self.done=True
                else:
                    try:self.persist_crash(f'控制器进程异常退出（代码 {self.process.exitcode}）。')
                    except (OSError,ValueError) as exc:
                        self.latest|={'kind':'done','status':'error','message':f'控制器进程异常退出，且结果写入失败：{exc}'};self.done=True
            elif self.latest['status']!='paused' and time.monotonic()-self.last_update>10:
                self.process.terminate();self.process.join(2)
                try:self.persist_crash('控制器超过 10 秒无响应，已结束实验进程。')
                except (OSError,ValueError) as exc:
                    self.latest|={'kind':'done','status':'error','message':f'控制器无响应，且结果写入失败：{exc}'};self.done=True
        return self.latest
    def persist_crash(self,message):
        folder=ROOT/'runs'/self.run_id;folder.mkdir(exist_ok=True)
        frames=[p for p in self.capture if p.get('kind')=='frame' and p.get('status') not in ('starting','ready')]
        if frames:self.capture=frames
        target_x=float((self.current_config or {}).get('target_x_deg',0))
        target_y=float((self.current_config or {}).get('target_y_deg',0))
        metrics=target_episode_metrics(self.capture,target_x,target_y)
        metrics['settling_time_s']=None
        summary={'id':self.run_id,'status':'error','message':message,'duration_s':self.latest.get('time',0),
          'sample_count':len(self.capture),**metrics,
          'limited_pct':100*sum(bool(p.get('limited')) for p in self.capture)/len(self.capture) if self.capture else 0,
          'created_at':time.strftime('%Y-%m-%d %H:%M:%S'),'controller':self.current_build['fingerprint'],
          'scope':self.current_build['scope'],'mass_calibrated':False,'seed':self.current_config['seed']}
        for name,value in [('summary',summary),('run',{'config':self.current_config,'build':self.current_build}),('telemetry',self.capture)]:
            (folder/(name+'.json')).write_text(json.dumps(value,ensure_ascii=False,indent=2),encoding='utf-8')
        try:write_csv(folder,self.capture)
        except (OSError,ValueError) as exc:summary['csv_error']=str(exc)
        self.latest|={'kind':'done','status':'error','message':message,'summary':summary};self.done=True
    @synchronized
    def drag(self,run_id,owner,point,first=False):
        if self.run_id==run_id and not self.done:
            self.commands.put(dict(action='drag',owner=owner,point=point,first=first,sent=time.monotonic()))
    @synchronized
    def command(self,action,**values):
        if self.process and self.process.is_alive():self.commands.put({'action':action,**values})
        else:raise ValueError('当前没有运行中的实验。')
    @synchronized
    def close(self):
        if self.process and self.process.is_alive():
            self.commands.put({'action':'stop'});self.process.join(3)
            if self.process.is_alive():self.process.terminate();self.process.join(2)
