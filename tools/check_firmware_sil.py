"""在独立进程运行真实 sketch，检查实际启停/保护路径；不连接硬件。"""
import json,math,multiprocessing as mp,queue,struct,sys,time,zlib
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from app.firmware_sil import FirmwareSIL,build_firmware_sil
from app.simulation import Experiment,run_experiment

def worker(case,dll,pipe):
    try:
        poses=[0.,0.,1.,-math.sin(math.radians(20)),0.,math.cos(math.radians(20))]
        nvs={'tvc-mount/imu2':list(struct.pack('<6f',*poses)),'tvc-mount/source':[2]}
        f=FirmwareSIL(dll,None if case=='empty_nvs' else nvs)
        f.command('hello');tick=0;heartbeat_at=f.now
        def run(ms,samples=True,heartbeats=True):
            nonlocal tick,heartbeat_at
            for _ in range(ms):
                if samples and tick%5==0:
                    f.imu(1,[1.,0.,0.],[0.,0.,0.]);f.imu(2,[0.,0.,1.],[0.,0.,0.])
                if heartbeats and f.now-heartbeat_at>=500000:f.send('heartbeat');heartbeat_at=f.now
                f.advance();tick+=1
        assert f.state['pwm_us']==[0,0,0] and not f.state['servo_enabled']
        run(2900);assert not f.state['calibrated'] and not f.state['esc_armed']
        run(250)
        if case=='empty_nvs':
            assert f.state['fault']=='MOUNT_REFERENCE_REQUIRED' and f.state['pwm_us']==[0,0,0]
            pipe.send({'case':case,'passed':True,'fault':f.state['fault']});return
        assert f.state['world_ready'] and f.state['calibrated'] and not f.state['fault']
        assert abs(f.state['samples1']-f.state['samples2'])<=1 and 625<=f.state['samples2']<=640
        if case=='protocol':
            before=f.state['bad_frames'];f.lib.sil_receive(b'{"cmd":"hello"}\t00000000\n');run(2)
            assert f.state['bad_frames']==before+1
            for fields,reason in [({'epoch':f.state['epoch']+1},'OLD_EPOCH'),({'device_t_us':0},'STALE_COMMAND'),({'boot':'badboot'},'SESSION_MISMATCH')]:
                seq=f.send('auto_motor_enable',**fields);run(2)
                ack=next(x for x in reversed(f.frames) if x['type']=='ack' and x['request_seq']==seq)
                assert not ack['ok'] and ack['reason']==reason
            assert not f.state['servo_enabled'] and not f.state['esc_armed']
        elif case=='source_switch':
            f.command('select_imu',source=1);run(3150)
            assert f.state['control_source']==1 and f.state['fault']=='MOUNT_REFERENCE_REQUIRED'
            assert not f.state['world_ready'] and f.state['pwm_us']==[0,0,0]
        else:
            f.command('auto_motor_enable')
            f.command('esc_config',confirmed=True,stop_us=1500,min_us=1000,max_us=2000,hold_ms=3000,hz=50)
            f.command('esc_arm',config_rev=f.state['config_rev']);arm_at=f.now
            assert f.state['esc_arming'] and not f.state['esc_armed']
            # 解锁等待期间只输出电调停止脉宽，未提前启动舵机。
            for _ in range(2990):
                run(1);assert not f.state['esc_armed'] and f.state['pwm_us'][:2]==[0,0]
                assert abs(f.state['pwm_us'][2]-1500)<1
            run(20);assert f.state['esc_armed'] and f.state['auto_enabled']
            assert f.now-arm_at>=3000000
            f.command('esc',us=1750)
            values=[]
            for _ in range(100):run(1);values.append(f.state['pwm_us'][2])
            jumps=[b-a for a,b in zip(values,values[1:])]
            assert max(jumps)<=6.2 and sum(x>.1 for x in jumps) in (9,10)
            if case=='imu_timeout':
                run(2100,samples=False)
                assert f.state['fault']=='IMU_TIMEOUT' and not f.state['servo_enabled'] and not f.state['esc_armed']
                assert f.state['pwm_us'][:2]==[0,0] and abs(f.state['pwm_us'][2]-1500)<1
            elif case=='session_timeout':
                run(1200,heartbeats=False)
                assert f.state['heartbeat_warning'] and f.state['esc_armed'] # 真实固件心跳只告警。
                run(4100,heartbeats=False)
                assert f.state['control_owner']==-2 and not f.state['esc_armed'] and not f.state['servo_enabled']
            elif case=='stop':
                f.command('stop')
                assert not f.state['servo_enabled'] and not f.state['esc_armed'] and not f.state['auto_enabled']
                assert f.state['pwm_us'][:2]==[0,0] and abs(f.state['pwm_us'][2]-1500)<1
        pipe.send({'case':case,'passed':True,'state':f.state})
    except BaseException as e:
        import traceback
        pipe.send({'case':case,'passed':False,'error':traceback.format_exc()})
    finally:pipe.close()

def main():
    build=build_firmware_sil(r'C:\Projects\代码\TVC_Electronics',persist=False)['build']
    ctx=mp.get_context('spawn');results=[]
    for case in ('empty_nvs','protocol','source_switch','imu_timeout','session_timeout','stop'):
        parent,child=ctx.Pipe(False);p=ctx.Process(target=worker,args=(case,build['dll'],child));p.start();child.close()
        if not parent.poll(45):p.terminate();raise RuntimeError(case+' timed out')
        result=parent.recv();p.join(3);parent.close();results.append(result)
        print(case,'PASS' if result['passed'] else result['error'],flush=True)
    # 闭环只验证真实流程接通和确定性，不要求为了好看而获得稳定结果。
    config=Experiment(duration_s=2,realtime=False,seed=431).model_dump()
    def experiment():
        s,h=run_experiment(config,build,'sil-offline-verification',queue.Queue(),queue.Queue(),record=False)
        assert s['status']=='completed',s['message']
        assert s['firmware_final_state']['esc_armed'] and s['preparation']['duration_s']>=9
        assert len(h)==100 and all('firmware_state' in p for p in h)
        return s,h
    # 各次 DLL 的全局状态不能在同进程重启；闭环回放另行使用进程入口。
    report={'build':build,'cases':results,'passed':all(r['passed'] for r in results)}
    (Path(__file__).resolve().parents[1]/'reports/firmware-sil-validation-20261031.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    assert report['passed'],'SIL behavioral checks failed'
    print('All original-firmware behavioral checks passed; physical fidelity is unverified.')

if __name__=='__main__':main()
