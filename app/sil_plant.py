"""MuJoCo 与完整飞控之间的线路和操作员步骤；不实现飞控决策。"""
import ctypes as ct,math,queue,time
import numpy as np
import mujoco
from .firmware_sil import FirmwareSIL

# 本次虚拟接线的已知安装姿态，不代表用户实物已经测量得到的矩阵。
# IMU2 水平，IMU1 竖直；三轴数据经逆安装旋转后进入真实寄存器读取路径。
MOUNTS=(np.array([[0.,0.,1.],[0.,1.,0.],[-1.,0.,0.]]),np.eye(3))

# 固件 2.5.15 起按实物标记交换了 X/Y。虚拟标定必须把模型坐标映射到同一组固件坐标，
# 否则闭环输出的扭矩会作用到另一根轴上。矩阵各行表示固件 +X/Y/Z 在模型坐标中的方向：
# 固件 +X = 模型 -Y，固件 +Y = 模型 +X，固件 +Z = 模型 +Z。
FIRMWARE_AXES_FROM_MODEL=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])

class SILPlant:
    def __init__(self,build):
        self.board=FirmwareSIL(build['dll']);self.last_heartbeat=self.board.now
        self.latest={};self.protocol=[]
        # 2.5.15+ 在倾角源交换 X/Y；旧快照未声明该字段，保持已标定轴不变。
        self.axis_mapping=FIRMWARE_AXES_FROM_MODEL if build.get('axis_mapping')=='swapped' else np.eye(3)

    def sample(self,accel,gyro):
        for source,mount in enumerate(MOUNTS,1):
            self.board.imu(source,mount.T@accel,mount.T@gyro)

    def tick(self):
        if self.board.now-self.last_heartbeat>=500000:
            self.board.send('heartbeat');self.last_heartbeat=self.board.now
        self.latest=self.board.advance(1000)
        if self.latest['fault']:raise RuntimeError('仿真固件故障：'+self.latest['fault'])
        return self.latest

    def output(self,out):
        state=self.latest or self.board.state
        # 使用 LEDC 量化后的实际输出，禁用通道输出为 0，绝不把目标角当实际 PWM。
        out.pwm_us[:]=state['pwm_us'][:2]
        esc=state['pwm_us'][2]
        out.throttle_pct=max(0.,min(100.,(esc-1500.)/5.)) if state['esc_armed'] else 0.
        out.estimated_lean_deg[:]=state['lean_deg'];out.pid[:]=state['pid']
        out.limited=int(state['limited']);out.status=0

    def command_us(self):
        """返回固件实际输出的逻辑舵角；通道未启用时返回 None，不能用 0 或中位代替。"""
        state=self.latest or self.board.state
        if not state.get('servo_enabled'):return None
        command=state.get('servo_command_us')
        return list(command[:2]) if command is not None else None

    def estimated_model_up(self):
        """把固件估计的重力方向换回仿真模型坐标，避免绘图时出现轴交换。"""
        state=self.latest or self.board.state
        up=state.get('estimated_up')
        return None if up is None else self.axis_mapping.T@np.asarray(up)

    def model_target(self,trim,command_us=None):
        """把固件实际 PWM 或给定逻辑指令经舵机中位、反向和行程换算成模型关节角。

        固件俯仰使用 270°逻辑刻度，驱动的是 180°实体舵机并带非对称脉宽补偿。
        因此必须从实际物理 PWM（或固件同一换算函数的输出）反推喷口转角。
        """
        state=self.latest or self.board.state
        if not state.get('servo_enabled'):return None
        center=state.get('servo_center_us');direction=state.get('servo_direction')
        if center is None or direction is None:
            # 随包旧版 DLL 没有中位和方向字段，保留原先的逻辑脉宽换算。
            pwm=command_us if command_us is not None else state.get('pwm_us',[1500.,1500.,0.])
            return np.array([(pwm[0]-1500)*math.pi/1000+trim,
                             (pwm[1]-1500)*math.radians(270)/2000])
        pwm=state.get('pwm_us',[0.,0.,0.])
        if command_us is not None:
            mapper=getattr(self.board.lib,'sil_servo_output_us',None)
            if mapper is None:
                return np.array([(command_us[0]-1500)*math.pi/1000+trim,
                                 (command_us[1]-1500)*math.radians(270)/2000])
            mapper.argtypes=[ct.c_int,ct.c_int];mapper.restype=ct.c_int
            pwm=[mapper(0,int(round(command_us[0]))),mapper(1,int(round(command_us[1])))]
        # 方位 360°/2000µs，俯仰实体 180°/2000µs；反向设置抵消舵盘机械反向。
        return np.array([trim+direction[0]*(pwm[0]-center[0])*math.pi/1000,
                         direction[1]*(pwm[1]-center[1])*math.pi/2000])

    def prepare(self,cfg,model,data,trim,outbox,commands,run_id):
        from .simulation import PreparationStopped,poses
        board=self.board;start=board.now;target_pose=data.qpos[:2].copy();data.qpos[:2]=0;data.qvel[:]=0
        # 完整固件解锁时通过 enableServosAtCenter() 把两轴置于协议中位；
        # 模型也从同一位置起步，避免自定义初始舵角与固件内部状态脱节。
        data.qpos[2]=trim;data.qpos[3]=0
        mujoco.mj_forward(model,data)
        wall=time.perf_counter();steps=0;phase='上电采样与校准';last_packet=0
        def step(held,vel=None):
            nonlocal steps,last_packet
            try:
                while True:
                    cmd=commands.get_nowait()
                    if cmd['action']=='stop':raise PreparationStopped()
            except queue.Empty:pass
            data.qpos[:2]=held;data.qvel[:2]=0 if vel is None else vel
            mujoco.mj_forward(model,data)
            if steps%5==0:self.sample(data.sensordata[3:6]/9.80665,np.degrees(data.sensordata[:3]))
            # 校准尚无安装参考时的故障是预期步骤，仍由真实协议恢复。
            if board.now-self.last_heartbeat>=500000:
                board.send('heartbeat');self.last_heartbeat=board.now
            self.latest=board.advance();steps+=1
            pwm=self.latest['pwm_us'][:2]
            if steps-last_packet>=20:
                last_packet=steps
                outbox.put({'kind':'frame','status':'starting','run_id':run_id,'time':0,'pose':poses(model,data),
                            'x':0.,'y':0.,'est_x':self.latest['lean_deg'][0],'est_y':self.latest['lean_deg'][1],
                            'pwm':pwm,'servo_deg':[math.degrees(data.qpos[2]-trim)+180,math.degrees(data.qpos[3])+135],
                            'thrust':0.,'throttle':0.,'pid':self.latest['pid'],'limited':False,'samples':self.latest['samples2'],
                            'age_ms':self.latest['sample_age_us']/1000,'rtf':1.,'gyro':[0.,0.,0.],'accel':[0.,0.,1.],
                            'message':phase,'firmware_state':self.latest})
            if cfg.realtime:
                wait=wall+steps*.001-time.perf_counter()
                if wait>.0001:time.sleep(min(wait,.01))

        board.command('hello')
        for _ in range(3100):step(np.zeros(2))
        # 虚拟安装标定经过原 mount_config/NVS/重新校准流程。
        # 不向飞控全局变量直接注入 worldReady、mountingMatrix 或 PID 状态。
        # 新版固件会载入默认重力参考；旧版首次上电会明确请求安装标定。
        if board.state['fault']!='MOUNT_REFERENCE_REQUIRED' and (board.state['fault'] or not board.state['world_ready']):
            raise RuntimeError('固件首次启动失败：'+(board.state['fault'] or '姿态参考尚未就绪'))
        phase='虚拟安装参考与重新校准'
        source=board.state['control_source'];mount=MOUNTS[source-1]
        upright=(mount.T@(self.axis_mapping.T@np.array([0.,0.,1.]))).tolist()
        horizontal=math.sin(math.radians(20))
        vertical=math.cos(math.radians(20))
        # 沿固件实物坐标 +X、-X、+Y、-Y 试倾，再转换成虚拟 IMU 原始坐标下的重力读数。
        poses_g=[(mount.T@(self.axis_mapping.T@np.array([x,y,vertical]))).tolist() for x,y in
                 ((-horizontal,0),(horizontal,0),(0,-horizontal),(0,horizontal))]
        if board.state['fault']=='MOUNT_REFERENCE_REQUIRED':
            board.command('mount_config',source_id=source,upright=upright,leaned=poses_g[0])
        else:
            board.command('mount_config',source_id=source,upright=upright,leaned=poses_g,bias=[0.,0.,0.])
        board.command('calibrate')
        for _ in range(3100):step(np.zeros(2))
        if board.state['fault'] or not board.state['world_ready']:raise RuntimeError('仿真固件静止校准失败：'+board.state['fault'])
        # 使用固件原有 pid_config 命令设置本次实验参数，不改写飞控内部状态。
        telemetry=board.telemetry or {}
        control=telemetry.get('control',{})
        if not all(k in control for k in ('azimuth_zero_deg','sign_x','sign_y')):
            raise RuntimeError('未收到飞控方向配置，不能应用仿真 PID。')
        model_fields={'model_enabled':False}
        if cfg.control_law=='model':
            from .model_control import model_compensation
            m=model_compensation(cfg)
            model_fields={'model_enabled':True,'model_bias':m['bias'],
                          'model_gravity':sum(m['gravity'],[]),'model_inverse':sum(m['inverse'],[]),
                          'model_accel_limit':m['acceleration_limit']}
        board.command('pid_config',kp_x=cfg.kp_x,ki_x=cfg.ki_x,kd_x=cfg.kd_x,
                      kp_y=cfg.kp_y,ki_y=cfg.ki_y,kd_y=cfg.kd_y,max_tilt_deg=cfg.correction_limit_deg,
                      azimuth_zero_deg=control['azimuth_zero_deg'],sign_x=control['sign_x'],sign_y=control['sign_y'],
                      **model_fields,**({} if cfg.control_law=='model' else {'trim_x_deg':cfg.trim_x_deg,'trim_y_deg':cfg.trim_y_deg}))
        if cfg.control_law=='pid':
            if cfg.cg_compensation_enabled:
                if not isinstance(control.get('compensation'),dict):
                    raise RuntimeError('当前飞控 SIL 快照未提供重心偏移补偿模式（需要 2.5.26 或更新），请重新编译完整固件。')
                board.command('compensation_config',enabled=True,gain=cfg.cg_comp_gain,
                              limit_deg=cfg.cg_comp_limit_deg,deadband_deg=cfg.cg_comp_deadband_deg,
                              leak_per_s=cfg.cg_comp_leak_per_s,
                              rate_limit_dps=cfg.cg_comp_rate_limit_dps)
            elif isinstance(control.get('compensation'),dict):
                board.command('compensation_config',enabled=False)
        phase='移动到实验初始姿态（台架固定，电机停止）'
        # 用已知关节速度带动陀螺数据，不能直接跳转姿态或向估计器写入真值。
        for i in range(1000):
            t=(i+1)/1000;s=t*t*(3-2*t);v=6*t*(1-t)
            step(target_pose*s,target_pose*v)
        for _ in range(300):step(target_pose)
        if cfg.throttle_mode=='tilt_rate':
            board.command('tilt_throttle_config',base_pct=cfg.throttle_pct,gain_pct_deg=cfg.throttle_tilt_gain,
                          rate_gain_pct_dps=cfg.throttle_rate_gain,max_pct=cfg.throttle_max_pct,
                          deadband_deg=cfg.throttle_deadband_deg,ramp_pct_s=cfg.throttle_ramp_pct_s)
        phase='电调停止脉宽保持'
        hold_ms=3000
        board.command('auto_motor_enable')
        board.command('esc_config',confirmed=True,stop_us=1500,min_us=1000,max_us=2000,hold_ms=hold_ms,hz=50)
        board.command('esc_arm',config_rev=board.state['config_rev'])
        for _ in range(hold_ms+100):
            step(target_pose)
            if board.state['fault']:raise RuntimeError('仿真固件电调解锁失败：'+board.state['fault'])
            if board.state['esc_armed']:break
        if not board.state['esc_armed']:raise RuntimeError('仿真固件尚未完成电调解锁。')
        if cfg.throttle_mode=='tilt_rate':board.command('auto_enable',tilt_throttle=True)
        else:board.command('esc',us=round(1500+cfg.throttle_pct*5))
        data.time=0
        mujoco.mj_forward(model,data);self.latest=board.state
        return {'status':'completed','duration_s':(board.now-start)/1e6,'source':'firmware calibration and ESC arming',
                'virtual_nvs':board.nvs(),'firmware_config':board.state.get('firmware_config',{}),
                'sensor_to_body':[m.tolist() for m in MOUNTS],
                'release_servo_deg':[math.degrees(data.qpos[2]-trim)+180,math.degrees(data.qpos[3])+135]}
