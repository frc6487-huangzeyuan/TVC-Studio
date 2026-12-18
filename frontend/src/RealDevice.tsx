import {useEffect,useRef,useState} from 'react';
import {Activity,Download,Square,Usb,Wifi} from 'lucide-react';
import {CartesianGrid,Line,LineChart,ReferenceLine,ResponsiveContainer,Tooltip,XAxis,YAxis} from 'recharts';
import './real-device.css';
import FirmwareBuild from './FirmwareBuild';
import ReachableTorquePanel from './ReachableTorquePanel';
import CompensationPanel from './CompensationPanel';
import CgEstimatePanel from './CgEstimatePanel';
import Scene from './Scene';
import {reading,traceChannel} from './deviceTrace';
import {deviceFrame,deviceServoAngles,deviceTilt} from './devicePose';
import type {DeviceModelBody} from './devicePose';

import IdeReplay from './IdeReplay';
import type {CgEstimate,Summary} from './types';

const liveReplay={id:'live'};
type Engine=Record<string,(...args:any[])=>any>;
type Packet={v:number;type:string;seq:number;t_us:number;boot:string;firmware:string;state:string;fault:string;warning?:string;calibrating:boolean;operating_mode:string;
 control_imu?:any;imus?:any[];imu2?:any;control?:any;outputs?:any;world?:any;config_rev?:number};
type Snapshot={mode:string|null;connecting:boolean;tele:Packet|null;lastRx:number;operation:string;stopping:number;heartbeat:boolean;autoFanWanted:boolean;autoThrottleWanted:boolean;mountProgress?:string;mountBaseline?:boolean;mountCount?:number;mountError?:string;mountAngle?:number|null};
type Entry={id:string;status:string;transport:string;count:number;started_utc:string;firmware?:string};
type Live={packet:Packet;transport:'usb'|'wifi';received:number};
type Point={time:number;x:number;y:number;target_x:number;target_y:number};
const format=(n:unknown,d=2)=>typeof n==='number'&&Number.isFinite(n)?n.toFixed(d):'—';
const targetInputText=(n:number)=>String(Number(n.toFixed(2)));
const LX824_RANGE_DEG=240,LX824_CENTER_DEG=120,LX824_LOGICAL_RANGE_DEG=270;
const vector=(v:unknown,d=2)=>Array.isArray(v)&&v.length===3?v.map(n=>format(n,d)).join(' / '):'—';
async function request(path:string,body?:unknown){const r=await fetch('/api/real'+path,body===undefined?undefined:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});const data=await r.json();if(!r.ok)throw new Error(typeof data.detail==='string'?data.detail:'请求失败');return data;}

const pidFields=[['kp-x','X · Kp'],['ki-x','X · Ki'],['kd-x','X · Kd'],['kp-y','Y · Kp'],['ki-y','Y · Ki'],['kd-y','Y · Kd'],['max-tilt','最大修正 / °'],['azimuth-zero','方位零位 / °'],['trim-x','X 配平偏转 / °'],['trim-y','Y 配平偏转 / °']] as const;
const throttleFields=[['throttle-base','基础油门 / %',25],['throttle-gain','目标误差增益 / %每度',0.5],['throttle-rate-gain','误差变化率阻尼 / %每度每秒',0.15],['throttle-max','油门上限 / %',60],['throttle-deadband','目标误差死区 / °',1],['throttle-ramp','变化速度 / %每秒',20]] as const;

const mountDirections=[
 [0,'↑ +X','沿内轴轴承连线，朝 Type-C 较近的一端','up'],
 [1,'↓ −X','沿内轴轴承连线，朝 Type-C 较远的一端','down'],
 [2,'← +Y','沿外轴轴承连线，朝图示左侧','left'],
 [3,'→ −Y','沿外轴轴承连线，朝图示右侧','right'],
] as const;

const cascadeDefaults:Record<string,number>={angle_kp_x:2,angle_kp_y:2,rate_kp_x:.3,rate_ki_x:0,rate_kd_x:0,rate_kp_y:.3,rate_ki_y:0,rate_kd_y:0,max_rate_dps:20,filter_ms:30,integral_limit_deg:3};
const cascadeFields:[string,string,number,number][]=[
 ['angle_kp_x','X 角度外环 P / s⁻¹',.001,10],['angle_kp_y','Y 角度外环 P / s⁻¹',.001,10],
 ['rate_kp_x','X 角速度内环 P / s',.001,10],['rate_kp_y','Y 角速度内环 P / s',.001,10],
 ['rate_ki_x','X 内环 I',0,2],['rate_ki_y','Y 内环 I',0,2],
 ['rate_kd_x','X 内环 D / s²',0,2],['rate_kd_y','Y 内环 D / s²',0,2],
 ['max_rate_dps','目标倾角速度上限 / °/s',1,90],['filter_ms','陀螺与 D 滤波 / ms',5,200],
 ['integral_limit_deg','内环积分限幅 / °',0,15],
];

export default function RealDevice({runs,api,replay,backendConnected,onActivityChange,projectPath,projectFirmware,sourceRevision,onRefreshSource,refreshing}:{runs:Summary[];api:(path:string)=>Promise<any>;replay:(id:string)=>void;backendConnected:boolean;onActivityChange:(active:boolean)=>void;projectPath?:string;projectFirmware?:string;sourceRevision:number;onRefreshSource:()=>void;refreshing:boolean}){
 const engine=useRef<Engine|null>(null),socket=useRef<WebSocket|null>(null),estimateSocket=useRef<WebSocket|null>(null),liveRef=useRef<Live|null>(null),recordId=useRef(''),trendKey=useRef(''),estimateBoot=useRef('');
 const [model,setModel]=useState<DeviceModelBody[]|null>(null),[modelError,setModelError]=useState('');
 const [snap,setSnap]=useState<Snapshot|null>(null),[live,setLive]=useState<Live|null>(null),[now,setNow]=useState(performance.now()),[points,setPoints]=useState<Point[]>([]);
 const [records,setRecords]=useState<Entry[]>([]),[recording,setRecording]=useState(false),[busy,setBusy]=useState(false),[error,setError]=useState(''),[notice,setNotice]=useState(''),[cgEstimate,setCgEstimate]=useState<CgEstimate|null>(null);
 const [servoX,setServoX]=useState(180),[servoY,setServoY]=useState(120),[motor,setMotor]=useState(25),[autoMotor,setAutoMotor]=useState(0),[propConfirmed,setPropConfirmed]=useState(false);
 const [targetX,setTargetX]=useState('0'),[targetY,setTargetY]=useState('0'),[targetDirty,setTargetDirty]=useState(false);
 const [thrustModeWanted,setThrustModeWanted]=useState<'EXHAUST'|'INTAKE'>('EXHAUST'),[thrustDirty,setThrustDirty]=useState(false);
 const [leadEnabled,setLeadEnabled]=useState(false),[leadZero,setLeadZero]=useState(80),[leadPole,setLeadPole]=useState(40),[leadDirty,setLeadDirty]=useState(false);
 const [cascadeEnabled,setCascadeEnabled]=useState(false),[cascadeValues,setCascadeValues]=useState(cascadeDefaults),[cascadeDirty,setCascadeDirty]=useState(false);
 const cascadeDirtyRef=useRef(false);
 const cgPressed=useRef(false);
 const [pidDirty,setPidDirty]=useState(false),[pidValues,setPidValues]=useState<Record<string,number>>({'kp-x':.6,'ki-x':0,'kd-x':.12,'kp-y':.6,'ki-y':0,'kd-y':.12,'max-tilt':15,'azimuth-zero':180,'sign-x':1,'sign-y':-1});
 const refresh=()=>request('/records').then(setRecords).catch(e=>setError(e.message));
 useEffect(()=>{
  const abort=new AbortController();
  fetch('/api/real/model',{signal:abort.signal}).then(async r=>{
   if(!r.ok)throw new Error(`台架模型读取失败（HTTP ${r.status}）`);
   setModel(await r.json());
  }).catch(e=>{if(!abort.signal.aborted)setModelError(e.message);});
  return()=>abort.abort();
 },[]);
 useEffect(()=>{let disposed=false;void refresh();const timer=setInterval(()=>setNow(performance.now()),500);
  const observer=window.BroadcastChannel?new BroadcastChannel(traceChannel):null;
  const onState=(e:Event)=>setSnap((e as CustomEvent<Snapshot>).detail);
  const onNotice=(e:Event)=>{const n=(e as CustomEvent<{message:string;type:string}>).detail;if(n.type==='error')setError(n.message);else setNotice(n.message);};
  const onDisconnected=()=>{observer?.postMessage(null);liveRef.current=null;setLive(null);setPoints([]);setCgEstimate(null);trendKey.current='';estimateBoot.current='';socket.current?.close();};
  const onTelemetry=(e:Event)=>{
   const data=(e as CustomEvent<{packet:Packet;transport:'usb'|'wifi'}>).detail;
   if(!data||!['usb','wifi'].includes(data.transport)||data.packet?.v!==10||data.packet?.type!=='telemetry')return;
   const current={packet:data.packet,transport:data.transport,received:performance.now()};liveRef.current=current;setLive(current);
   const sample=reading(current.packet);
   if(sample)observer?.postMessage(sample);
   const p=current.packet,values=p.control?.error_deg;
   if(p.control?.tilt_valid&&Array.isArray(values)&&values.length>=2&&values.slice(0,2).every(Number.isFinite)){
    const key=p.boot+':'+String(p.world?.reference_id??'');const changed=key!==trendKey.current;trendKey.current=key;
    // 固件 error_deg 顺序为 roll / pitch；原页面把 pitch 作为 X。
    const target=p.control?.tilt_target_active&&Array.isArray(p.control?.tilt_target_deg)?p.control.tilt_target_deg:[0,0];
    setPoints(old=>[...(changed?[]:old),{time:p.t_us/1e6,x:values[1],y:values[0],target_x:target[0],target_y:target[1]}].filter(v=>v.time>=p.t_us/1e6-30));
   }
   const ws=socket.current;if(ws?.readyState===WebSocket.OPEN){
    if(ws.bufferedAmount>1024*1024){setError('本地采集写入跟不上实时数据，已结束采集；请检查磁盘。');ws.close();}
    else ws.send(JSON.stringify({type:'telemetry',transport:current.transport,packet:p}));
   }
   const estimate=estimateSocket.current;
   if(estimate?.readyState===WebSocket.OPEN&&estimate.bufferedAmount<64*1024){
    if(estimateBoot.current&&estimateBoot.current!==p.boot)estimate.send(JSON.stringify({type:'reset'}));
    estimateBoot.current=p.boot;
    estimate.send(JSON.stringify({type:'telemetry',packet:p}));
   }
  };
  window.addEventListener('tvc-native-state',onState);window.addEventListener('tvc-native-notice',onNotice);
  window.addEventListener('tvc-native-disconnected',onDisconnected);window.addEventListener('tvc-native-telemetry',onTelemetry);
  const controlUrl='/device-console/native-control.mjs';import(/* @vite-ignore */ controlUrl).then(m=>{if(!disposed){engine.current=m as Engine;m.activate();}}).catch(e=>setError(`加载原飞控控制代码失败：${e.message}`));
  return()=>{observer?.postMessage(null);observer?.close();disposed=true;clearInterval(timer);window.removeEventListener('tvc-native-state',onState);window.removeEventListener('tvc-native-notice',onNotice);window.removeEventListener('tvc-native-disconnected',onDisconnected);window.removeEventListener('tvc-native-telemetry',onTelemetry);socket.current?.close();socket.current=null;const stopping=engine.current?.deactivate();engine.current=null;void Promise.resolve(stopping).finally(()=>onActivityChange(false));};
 },[]);
 const connected=!!snap?.mode,fresh=connected&&!!live&&now-live.received<2500,tele=fresh?live.packet:null,opBusy=!!snap?.operation||!!snap?.stopping;
 useEffect(()=>{
  setCgEstimate(null);
  estimateSocket.current?.close();estimateSocket.current=null;
  if(!connected||!backendConnected)return;
  let disposed=false,retry:ReturnType<typeof setTimeout>;
  const open=()=>{
   if(disposed)return;
   estimateBoot.current='';
   const ws=new WebSocket(`${location.protocol==='https:'?'wss':'ws'}://${location.host}/api/cg-estimate/ws`);
   estimateSocket.current=ws;
   ws.onmessage=e=>{try{const data=JSON.parse(e.data);if(!disposed&&data?.type==='estimate')setCgEstimate(data.estimate??null);}catch{}};
   ws.onclose=()=>{if(estimateSocket.current===ws)estimateSocket.current=null;if(!disposed)retry=setTimeout(open,1200);};
   ws.onerror=()=>ws.close();
  };
  open();
  return ()=>{disposed=true;clearTimeout(retry);estimateSocket.current?.close();estimateSocket.current=null;};
 },[connected,backendConnected]);
 useEffect(()=>{onActivityChange(connected||recording||!!snap?.connecting);},[connected,recording,snap?.connecting,onActivityChange]);
 useEffect(()=>{if(!backendConnected&&connected){setError('本地引擎已断开，已请求停止设备输出并断开连接。');void engine.current?.disconnect(true);}},[backendConnected,connected]);
 const outputActive=!!(tele?.outputs?.servo_enabled||tele?.outputs?.cg_servo?.enabled||tele?.outputs?.esc_armed||tele?.outputs?.esc_arming);
 const ready=!!(fresh&&tele&&!tele.fault&&!tele.calibrating&&tele.control_imu?.valid),manual=tele?.operating_mode==='MANUAL',attitude=tele?.operating_mode==='ATTITUDE';
 const legacyMountSupported=fresh&&tele?.control?.mount_method==='TWO_POSE';
 const canLegacyMount=!!(legacyMountSupported&&attitude&&!tele?.calibrating&&!outputActive&&!opBusy);
 const mountSupported=tele?.control?.mount_method==='GUIDED_TILT_4',mountSaved=tele?.control?.mount_reference_ready===true;
 const canMount=!!(fresh&&mountSupported&&attitude&&tele?.control_imu?.valid&&!opBusy&&!tele.calibrating&&!outputActive);
 const mountAngle=snap?.mountAngle,hasUpright=mountSupported&&!!snap?.mountBaseline;
 const mountCount=snap?.mountCount??0,nextDirection=mountDirections[mountCount],allTilted=mountCount===mountDirections.length;
 const mountHint=!fresh?'连接飞控后可标定。':!mountSupported?'四向标定需要 2.5.12 或支持该功能的新版固件。':
  !attitude?'请先切换到姿态回中模式。':outputActive?'请先点击「全部停止」。':
  !tele?.control_imu?.valid?'等待当前 IMU 的有效数据。':tele.calibrating?'正在静止校准，请等待结束。':
  snap?.operation==='mount-save'?'正在校验回正并保存，请保持竖直静止…':snap?.operation?.startsWith('mount-')?'正在采集，请保持静止…':snap?.mountError?snap.mountError:
  allTilted?'四个方向已采集，请回到竖直，静止后保存。':hasUpright?`已采集 ${mountCount}/4。下一方向 ${nextDirection?.[1]}。`:
  mountSaved?'当前 IMU 已保存安装方向。可沿标记的轴小幅试倾，核对 X/Y 读数。':'让箭体竖直，静止后采集。';
  const world=!!tele?.world?.valid,auto=!!tele?.control?.auto_enabled,armed=!!tele?.outputs?.esc_armed,arming=!!tele?.outputs?.esc_arming,servoOn=!!tele?.outputs?.servo_enabled&&!auto&&tele?.outputs?.elevation_bus?.enabled!==false;
 const servoOutputOn=!!tele?.outputs?.servo_enabled,targetTilt=tele?.control?.tilt_target_deg,targetActive=tele?.control?.tilt_target_active===true;
 const chartTargetX=targetActive&&Number.isFinite(targetTilt?.[0])?targetTilt[0]:0;
 const chartTargetY=targetActive&&Number.isFinite(targetTilt?.[1])?targetTilt[1]:0;
 const currentX=Array.isArray(tele?.control?.error_deg)?tele.control.error_deg[1]:null,currentY=Array.isArray(tele?.control?.error_deg)?tele.control.error_deg[0]:null;
 const targetSupported=!!(fresh&&tele?.control?.tilt_target_active!==undefined&&Array.isArray(targetTilt)&&targetTilt.length===2&&targetTilt.every(Number.isFinite));
 const canSetTarget=!!(targetSupported&&attitude&&targetActive&&servoOutputOn&&!tele?.calibrating&&!opBusy);
 const targetLimit=tele?.control?.tilt_target_mode==='THRUST_TORQUE'?20:10;
 const targetXValue=Number(targetX),targetYValue=Number(targetY),targetInputValid=targetX.trim()!==''&&targetY.trim()!==''&&Number.isFinite(targetXValue)&&Number.isFinite(targetYValue)&&Math.abs(targetXValue)<=targetLimit&&Math.abs(targetYValue)<=targetLimit;
 const targetReadback=!!(fresh&&targetActive&&Array.isArray(targetTilt)&&targetTilt.length===2&&targetTilt.every(Number.isFinite));
 const targetModeLabel=tele?.control?.tilt_target_mode==='THRUST_TORQUE'?'推力力矩闭环':tele?.control?.tilt_target_mode==='CASCADE_PID'?'双环 PID':'向量 PID';
 const targetError=Array.isArray(tele?.control?.tilt_target_error_deg)&&tele.control.tilt_target_error_deg.length===2&&tele.control.tilt_target_error_deg.every(Number.isFinite)?tele.control.tilt_target_error_deg:null;
 const targetStateText=!fresh?'等待飞控遥测':!targetSupported?'当前固件未提供目标倾角，请更新飞控':!targetActive?'目标未启用 · 启动自动控制后可设置':!targetReadback?'等待设备读回目标':tele?.control?.tilt_target_reached?'已进入 ±1° · 持续保持目标':'正在调节并持续保持目标';
 const thrustDirection=tele?.control?.thrust_direction==='INTAKE'?'INTAKE':tele?.control?.thrust_direction==='EXHAUST'?'EXHAUST':null;
 const canSetThrustDirection=!!(fresh&&thrustDirection&&!outputActive&&!tele?.calibrating&&!opBusy);
 const cascade=tele?.control?.cascade;
 const canConfigureCascade=!!(fresh&&attitude&&cascade&&!outputActive&&!tele?.calibrating&&!opBusy&&!tele?.control?.model_enabled);
 const bounds=(value:unknown,fallback:number[])=>Array.isArray(value)&&value.length===2&&value.every(Number.isFinite)&&value[0]<=value[1]?value:fallback;
 const azimuthBounds=bounds(tele?.outputs?.azimuth_limits_deg,[180,360]);
 const azMin=Math.max(180,azimuthBounds[0]),azMax=Math.min(360,azimuthBounds[1]);
 const [elMin,elMax]=bounds(tele?.outputs?.elevation_limits_deg,[110.025,159.975]);
 const cg=tele?.outputs?.cg_servo,cgSupported=!!cg&&typeof cg.enabled==='boolean';
 const pitchOutputRange=tele?.outputs?.servo_output_range_deg?.[1];
 const canCg=!!(ready&&cgSupported&&!armed&&!arming&&!opBusy);
  const observedOutputs=(tele??live?.packet)?.outputs,elevationBus=tele?.outputs?.elevation_bus;
  const hasElevationBus=!!elevationBus&&typeof elevationBus==='object';
  const lx824=observedOutputs?(!!observedOutputs.elevation_bus||observedOutputs.servo_output_range_deg?.[1]===LX824_RANGE_DEG):true;
  const pitchReversed=tele?.control?.servo_calibration?.elevation_reversed===true;
  const logicalToLxPhysical=(logical:number)=>Math.max(0,Math.min(LX824_RANGE_DEG,LX824_CENTER_DEG+(pitchReversed?-1:1)*(logical-135)*LX824_RANGE_DEG/LX824_LOGICAL_RANGE_DEG));
  const [manualElMin,manualElMax]=lx824?bounds(tele?.outputs?.elevation_manual_limits_deg,[0,LX824_RANGE_DEG]):[elMin,elMax];
  const pitchControlMin=manualElMin,pitchControlMax=manualElMax,pitchCenterDeg=lx824?LX824_CENTER_DEG:135;
  const mappedElMin=logicalToLxPhysical(elMin),mappedElMax=logicalToLxPhysical(elMax);
  const elMinPhysical=lx824?Math.min(mappedElMin,mappedElMax):elMin,elMaxPhysical=lx824?Math.max(mappedElMin,mappedElMax):elMax;
  useEffect(()=>{setServoX(v=>Math.max(azMin,Math.min(azMax,v)));},[azMin,azMax]);
  useEffect(()=>{setServoY(pitchCenterDeg);},[lx824]);
  useEffect(()=>{setServoY(v=>Math.max(pitchControlMin,Math.min(pitchControlMax,v)));},[pitchControlMin,pitchControlMax]);
   const tilt=deviceTilt(world,tele?.world?.r_bw),servo=deviceServoAngles(tele?.outputs?.servo_deg,tele?.outputs?.servo_us);
  const pitchCommandAngle=hasElevationBus&&Number.isFinite(elevationBus.angle_deg)?elevationBus.angle_deg:servo?(lx824?logicalToLxPhysical(servo[1]):servo[1]):null;
  const pitchCommandPosition=hasElevationBus&&Number.isFinite(elevationBus.position)?Math.round(elevationBus.position):pitchCommandAngle!==null?Math.round(pitchCommandAngle*1000/LX824_RANGE_DEG):null;
 const frameServo=servo?(lx824?[servo[0],pitchCommandAngle??logicalToLxPhysical(servo[1])] as [number,number]:servo):null;
 const frame=model?deviceFrame(model,tilt,frameServo,lx824?LX824_CENTER_DEG:135):null;
 const transport=live?.transport==='usb'||snap?.mode==='serial'?'USB':'Wi-Fi';
 const linkStatus=snap?.connecting?'正在连接':!connected?'未连接':fresh?`${transport} 已连接`:live?'遥测超时':`等待 ${transport} 遥测`;
 const modelStatus=tilt?(servo?'实时倾斜与舵机指令':'实时倾斜 · 云台参考位'):servo?'舵机指令 · 箭体参考位':'参考姿态';
 useEffect(()=>{if(!snap?.autoFanWanted)setAutoMotor(0);},[snap?.autoFanWanted]);
 useEffect(()=>{if(!targetActive){setTargetX('0');setTargetY('0');setTargetDirty(false);}},[targetActive]);
 useEffect(()=>{
  if(targetActive&&!targetDirty&&Array.isArray(targetTilt)&&targetTilt.length===2&&targetTilt.every(Number.isFinite)){
   setTargetX(targetInputText(targetTilt[0]));setTargetY(targetInputText(targetTilt[1]));
  }
 },[targetActive,targetDirty,targetTilt?.[0],targetTilt?.[1]]);
 useEffect(()=>{if(thrustDirection&&!thrustDirty)setThrustModeWanted(thrustDirection);},[thrustDirection,thrustDirty]);
 useEffect(()=>{const p=tele,c=p?.control,pid=c?.pid;if(!fresh||pidDirty||!pid?.x||!pid?.y)return;
  setPidValues({'kp-x':pid.x.kp,'ki-x':pid.x.ki,'kd-x':pid.x.kd,'kp-y':pid.y.kp,'ki-y':pid.y.ki,'kd-y':pid.y.kd,'max-tilt':pid.output_limit_deg,'azimuth-zero':c.azimuth_zero_deg,'sign-x':c.sign_x,'sign-y':c.sign_y,'trim-x':pid.trim_x_deg??0,'trim-y':pid.trim_y_deg??0});
 },[tele?.config_rev,fresh,pidDirty]);
 const invoke=(label:string,fn:string,...args:any[])=>{setError('');setNotice('');const e=engine.current;if(!e){setError('控制代码尚未加载。');return;}void e.run(label,()=>e[fn](...args));};
 const cgStart=(direction:number)=>{if(cgPressed.current)return;cgPressed.current=true;invoke('','startCgJog',direction);};
 const cgHold=()=>{if(!cgPressed.current)return;cgPressed.current=false;invoke('','holdCgServo');};
 useEffect(()=>{const lead=tele?.control?.phase_lead;if(!fresh||leadDirty||!lead)return;setLeadEnabled(lead.enabled===true);setLeadZero(lead.zero_ms);setLeadPole(lead.pole_ms);},[tele?.control?.phase_lead?.enabled,tele?.control?.phase_lead?.zero_ms,tele?.control?.phase_lead?.pole_ms,fresh,leadDirty]);
 const applyPhaseLead=async()=>{setError('');setNotice('');try{if(!engine.current)throw new Error('控制代码尚未加载。');await engine.current.configurePhaseLead(leadEnabled,leadZero,leadPole);setLeadDirty(false);setNotice('超前反馈已由设备回传确认。');}catch(e){setError(e instanceof Error?e.message:String(e));}};
 // 遥测 effect 可能在用户输入后才执行；同步草稿标记防止旧回读覆盖刚勾选的状态。
 useEffect(()=>{if(!fresh||cascadeDirtyRef.current||!cascade)return;setCascadeEnabled(cascade.enabled===true);setCascadeValues(Object.fromEntries(Object.keys(cascadeDefaults).map(key=>[key,cascade[key]])));},[fresh,cascadeDirty,cascade]);
 const applyCascade=async()=>{setError('');setNotice('');try{if(!engine.current)throw new Error('控制代码尚未加载。');await engine.current.configureCascade({enabled:cascadeEnabled,...cascadeValues});cascadeDirtyRef.current=false;setCascadeDirty(false);setNotice('双环 PID 已由设备回传确认。');}catch(e){setError(e instanceof Error?e.message:String(e));}};
 const applyPid=async()=>{setError('');try{if(!engine.current)throw new Error('控制代码尚未加载。');await engine.current.applyPid();setPidDirty(false);setNotice('PID 已由设备回传确认。');}catch(e){setError(e instanceof Error?e.message:String(e));}};
 const sendTarget=async(x=Number(targetX),y=Number(targetY))=>{setError('');setNotice('');try{if(!Number.isFinite(x)||!Number.isFinite(y)||Math.abs(x)>targetLimit||Math.abs(y)>targetLimit)throw new Error('目标倾角必须在 X/Y 各 ±'+targetLimit+'° 内');if(!engine.current)throw new Error('控制代码尚未加载。');await engine.current.setAttitudeTarget(x,y);setTargetX(targetInputText(x));setTargetY(targetInputText(y));setTargetDirty(false);setNotice('目标倾角已由飞控确认，控制器将持续保持该目标。');}catch(e){setError(e instanceof Error?e.message:String(e));}};
 const sendThrustDirection=async()=>{setError('');setNotice('');try{if(!engine.current)throw new Error('控制代码尚未加载。');await engine.current.setThrustDirection(thrustModeWanted);setThrustDirty(false);setNotice('推力方向已由飞控确认。');}catch(e){setError(e instanceof Error?e.message:String(e));}};
 const start=async()=>{if(!liveRef.current||performance.now()-liveRef.current.received>=2500)return;setBusy(true);setError('');let started=false;
  try{const meta=await request('/record/start',{transport:liveRef.current.transport});started=true;recordId.current=meta.id;
   const ws=new WebSocket(`${location.protocol==='https:'?'wss':'ws'}://${location.host}/api/real/record/ws/${encodeURIComponent(meta.id)}`);socket.current=ws;
   await new Promise<void>((resolve,reject)=>{ws.onopen=()=>resolve();ws.onerror=()=>reject(new Error('无法连接本地采集服务'));});
   ws.onmessage=e=>{try{const p=JSON.parse(e.data);if(p.type==='error')setError(p.message);}catch{setError('采集服务返回了无法识别的数据');}};
   ws.onclose=()=>{if(socket.current===ws)socket.current=null;setRecording(false);setBusy(false);void refresh();};
   if(!liveRef.current||performance.now()-liveRef.current.received>=2500||liveRef.current.transport!==meta.transport){ws.send(JSON.stringify({type:'stop'}));throw new Error('设备连接在采集启动时中断，请重新连接。');}
   setRecording(true);
  }catch(e){socket.current?.close();socket.current=null;if(started)await request('/record/stop',{}).catch(()=>{});setError(e instanceof Error?e.message:String(e));}finally{setBusy(false);}
 };
 const stop=()=>{const ws=socket.current;setBusy(true);if(ws?.readyState===WebSocket.OPEN)ws.send(JSON.stringify({type:'stop'}));else{ws?.close();void request('/record/stop',{}).then(refresh).catch(e=>setError(e.message)).finally(()=>setBusy(false));}setRecording(false);};
 const [showReplay,setShowReplay]=useState(false);
 const sensor=(s:any)=>s?`${s.status??'—'} · ${format(s.sample_hz,1)} Hz · ${format(s.temperature??s.temp_c,1)} ℃`:'等待数据';
 return <div className="real-page">
  <div className="page-heading"><div><h1>真实飞控与数据采集</h1></div>
   <button className="button secondary" aria-expanded={showReplay} onClick={()=>setShowReplay(!showReplay)}>{showReplay?'收起回放':'实时回放'}</button>
  </div>
  {showReplay&&<section className="panel flight-ide device-replay">
   <IdeReplay runs={runs} api={api} visible initial={liveReplay}/>
  </section>}
  {error&&<p className="tuning-inline-error" role="alert">{error}</p>}{notice&&<p className="field-note" role="status">{notice}</p>}
  <div className="real-workbench">
   <figure className="panel real-scene" aria-label="真实飞控台架模型">
    {frame?<Scene frame={frame} deviceStatus={{text:modelStatus,live:!!(tilt||servo)}}/>:<div className="scene-wrap"><div className={`scene-loading${modelError?' error':''}`}>{modelError||'正在载入台架模型…'}</div></div>}
    <figcaption>姿态估计 · 舵机指令角</figcaption>
   </figure>
   <section className="panel real-connection" aria-labelledby="real-connection-title">
    <div className="real-heading"><div><h2 id="real-connection-title">设备连接</h2><p>{tele?.firmware?`固件 ${tele.firmware}`:connected?'等待有效的设备数据':'Wi-Fi 热点 · TVC-Bench'}</p></div><span className={`state-pill ${fresh?'':connected&&live?'error':'stopped'}`} role="status"><i/>{linkStatus}</span></div>
    <div className="real-connect-actions">
     {connected?<><button className="button secondary" onClick={()=>invoke('','disconnect')}>断开连接</button><button className="button danger" onClick={()=>invoke('舵机和电机已全部停止。','stopAll')}>全部停止</button></>:<><button className="button primary" disabled={!!snap?.connecting||!engine.current} onClick={()=>invoke('','connectUsb')}><Usb size={16}/>连接 USB</button><button className="button secondary" disabled={!!snap?.connecting||!engine.current} onClick={()=>invoke('','connectWifi')}><Wifi size={16}/>连接 Wi-Fi</button></>}
    </div>
    <div className="real-metrics">
     <div><span>飞控状态</span><b>{tele?.state??'—'}</b></div><div><span>故障 / 告警</span><b>{tele?(tele.fault||tele.warning||'无'):'—'}</b></div>
     <div><span>控制 IMU</span><b>{tele?.control?.source_id?'IMU'+tele.control.source_id:'—'}</b></div><div><span>电调 PWM 指令</span><b>{tele?`${format(tele.outputs?.esc_us,0)} µs`:'—'}</b></div>
     <div className="real-metric-wide"><span>{lx824?'舵机方位 / 俯仰实体指令（非反馈）':'舵机方位 / 俯仰逻辑指令'}</span><b>{servo||pitchCommandAngle!==null?`${format(servo?.[0],1)}° / ${format(lx824?pitchCommandAngle:servo?.[1],1)}°`:'—'}</b></div>
    </div>
    <div className="real-capture"><p className="field-note">{recording?`正在采集 · ${recordId.current}`:'等待遥测'}</p>{recording?<button className="button secondary" onClick={stop}><Square size={14}/>结束采集</button>:<button className="button secondary" onClick={start} disabled={!fresh||busy}><Activity size={14}/>{busy?'准备采集…':'开始采集'}</button>}</div>
   </section>
  </div>
  <section className="panel real-overview"><div className="real-heading"><div><h2>设备遥测</h2><p>实线 · 当前倾角　虚线 · 目标倾角</p></div></div>
   <div className="real-metrics"><div><span>姿态估计 Roll / Pitch / Yaw</span><b>{fresh&&world?(tele?.world?.euler_deg||[]).map((n:number)=>format(n,1)+'°').join(' / '):'—'}</b></div><div><span>控制源加速度 · g</span><b>{fresh&&tele?.control_imu?.valid?(tele.control_imu.a||[]).map((n:number)=>format(n,2)).join(' / '):'—'}</b></div><div><span>控制源角速度 · °/s</span><b>{fresh&&tele?.control_imu?.valid?(tele.control_imu.g||[]).map((n:number)=>format(n,1)).join(' / '):'—'}</b></div><div><span>PID 输出受限</span><b>{fresh&&tele?.control?.pid?(tele.control.pid.limited?'是':'否'):'—'}</b></div></div>
   {fresh&&<p className="field-note" role="status">{lx824?(hasElevationBus?`俯仰 LX-824 总线指令：${elevationBus.enabled?'允许发送':'停止发送'} · 实体 ${format(pitchCommandAngle,1)}°（位置 ${format(pitchCommandPosition,0)}/1000）· 移动时间 ${format(elevationBus.move_ms,0)} ms · 硬件范围 0–240°，中位 ${LX824_CENTER_DEG}°。`:`俯仰 LX-824 实体范围 0–240°，中位 ${LX824_CENTER_DEG}°：由逻辑角换算的指令 ${format(pitchCommandAngle,1)}°（位置 ${format(pitchCommandPosition,0)}/1000）。`):`旧固件兼容：俯仰逻辑指令 ${format(pitchCommandAngle,1)}°（未报告 LX-824 总线遥测）。`} 俯仰数值均为最近下发指令，不是舵机位置反馈。</p>}
   <div className="real-chart">{points.length?<ResponsiveContainer width="100%" height="100%"><LineChart data={points}><CartesianGrid stroke="#34434d" strokeDasharray="3 6"/><XAxis dataKey="time" type="number" domain={['dataMin','dataMax']} tickFormatter={v=>format(v,1)+'s'} tick={{fill:'#8396a4',fontSize:10}}/><YAxis tick={{fill:'#8396a4',fontSize:10}} unit="°"/><Tooltip contentStyle={{background:'#222b33',border:'1px solid #3c4853',borderRadius:8}}/><ReferenceLine y={chartTargetX} name="X 目标" stroke="var(--accent)" strokeDasharray="6 4" ifOverflow="extendDomain" label={{value:'X 目标',fill:'var(--accent)',fontSize:10,position:'insideTopLeft'}}/><ReferenceLine y={chartTargetY} name="Y 目标" stroke="var(--teal)" strokeDasharray="6 4" ifOverflow="extendDomain" label={{value:'Y 目标',fill:'var(--teal)',fontSize:10,position:'insideBottomLeft'}}/><Line name="X 实际倾角" dataKey="x" stroke="var(--accent)" dot={false} isAnimationActive={false}/><Line name="Y 实际倾角" dataKey="y" stroke="var(--teal)" dot={false} isAnimationActive={false}/></LineChart></ResponsiveContainer>:<div className="tuning-empty">等待飞控回传姿态倾角。</div>}</div>
  </section>
  <section className="panel real-source"><div className="real-heading"><div><h2>飞控源码</h2><p>{projectPath||'请在飞控 IDE 中选择工程目录'}</p></div><button className="button secondary compact" disabled={!projectPath||refreshing} onClick={onRefreshSource}>{refreshing?'正在刷新…':'刷新飞控源码'}</button></div><p className="field-note">源码版本 · {projectFirmware||'未识别'}</p></section>
  <FirmwareBuild projectPath={projectPath} revision={sourceRevision}/>
  {legacyMountSupported?<section className="panel real-mount"><div className="real-heading"><div><h2>安装方向标定</h2><p>选择水平安装的主 IMU，以 Type-C／轴承侧为机体 +X，箭头方向为 +Z。</p></div><span className="status-pill">{!fresh?'等待连接':!legacyMountSupported?'固件不支持':tele?.control?.mount_reference_ready?'方向已保存':'待标定'}</span></div>
   <label className="real-mount-source">主 IMU<select aria-label="安装方向标定的 IMU" value={tele?.control?.source_id??2} disabled={!fresh||opBusy||outputActive||!!tele?.calibrating} onChange={e=>invoke('已切换 IMU，请重新采集竖直姿态。','switchImuSource',Number(e.target.value))}><option value={1}>IMU1 · 0x68 · INT GPIO8</option><option value={2}>IMU2 · 0x69 · INT GPIO2</option></select></label>
   <ol className="real-mount-steps"><li>停止舵机和电机，让箭体竖直静止，采集姿态。</li><li>将箭头朝 Type-C／轴承侧倾斜 10～25°，保持静止后采集并保存。</li><li>恢复竖直，再做静止校准。方向和主 IMU 选择保存在设备中。</li></ol>
   <div className="real-actions"><button className="button secondary compact" disabled={!canLegacyMount} onClick={()=>invoke('竖直姿态已采集，请按步骤②倾斜。','captureMount',false)}>① 采集竖直姿态</button><button className="button secondary compact" disabled={!canLegacyMount||!snap?.mountBaseline} onClick={()=>invoke('方向已保存，请恢复竖直并做静止校准。','captureMount',true)}>② 采集倾斜并保存</button><button className="button primary compact" disabled={!canLegacyMount||!tele?.control?.mount_reference_ready} onClick={()=>invoke('正在校准，请保持竖直静止。','recalibrate')}>③ 竖直静止校准</button></div>
   <p className="field-note" role="status">{!fresh?'连接设备后可标定。':!legacyMountSupported?'当前固件未报告两姿态标定能力，需要更新到支持该功能的主控固件。':snap?.mountProgress||(!attitude?'请先在飞控操作中切换到姿态模式。':tele?.calibrating?'正在静止校准，请等待结束。':outputActive?'请先停止舵机和电机输出。':tele?.fault==='MOUNT_REZERO_REQUIRED'?'安装方向已保存，请恢复竖直并执行步骤③。':tele?.control?.mount_ready?'当前 IMU 静止校准已通过；更换安装方向后重新标定。':'等待采集竖直姿态。')}</p>
   <p className="field-note">标定不会启动输出。机械零位、舵机正方向和实际推力方向仍需实物核对。</p>
  </section>:
  <section className="panel imu-mount" aria-labelledby="imu-mount-title">
   <div className="real-heading"><div><h2 id="imu-mount-title">IMU 安装方向标定</h2><p>{tele?.control?.source_id?'当前控制源 · IMU'+tele.control.source_id:'每路 IMU 单独标定'}</p></div><span className="status-pill">{mountSaved?'方向已保存':!fresh?'等待设备':mountSupported?'待标定':'固件待更新'}</span></div>
   <div className="imu-mount-layout">
    <fieldset className="imu-mount-directions">
     <legend>箭头倾斜方向 · 台架俯视</legend>
     <div className="imu-mount-compass">{mountDirections.map(([direction,label,detail,position])=>
      <span key={direction} className={position} title={detail} aria-current={hasUpright&&direction===mountCount?'step':undefined}
        data-captured={direction<mountCount}>{label}{direction<mountCount?' ✓':''}</span>)}
      <span className="imu-mount-pivot" aria-hidden="true">●</span>
     </div>
    </fieldset>
    <div>
     <p className="field-note">从上方看，把内轴轴承连线上靠近 Type-C 的一端对准图的上方。按图示方向移动箭头。</p>
     <ol className="imu-mount-steps"><li>箭体竖直静止，采集参考。</li><li>依次采集 +X、−X、+Y、−Y。每次倾斜约 15° 后保持静止，可采集范围 8～30°。</li><li>四向采完后回到竖直，保持静止并保存到当前 IMU。</li></ol>
     {hasUpright&&nextDirection&&<p className="field-note">本次倾斜 <b>{nextDirection[1]}</b> · {nextDirection[2]}</p>}
     {hasUpright&&<p className="field-note">相对竖直倾角 <b>{format(mountAngle,1)}°</b></p>}
     {mountSaved&&tele?.control?.tilt_valid&&<p className="field-note">当前倾向 <b>X {format(tele.control.error_deg?.[1],1)}° · Y {format(tele.control.error_deg?.[0],1)}°</b></p>}
    </div>
   </div>
   <div className="real-actions">
    <button className="button secondary compact" disabled={!canMount||hasUpright} onClick={()=>invoke('','captureMount','upright')}>① 采集竖直</button>
    <button className="button secondary compact" disabled={!canMount||!hasUpright||!nextDirection} onClick={()=>invoke('','captureMount','leaned',mountCount)}>{nextDirection?'② 采集 '+nextDirection[1]:'② 四向采集完成'}</button>
    <button className="button primary compact" disabled={!canMount||!allTilted||mountAngle==null||mountAngle>3} onClick={()=>invoke('安装方向已由飞控确认保存。','captureMount','save')}>③ 回正并保存</button>
    {hasUpright&&<button className="button secondary compact" disabled={opBusy} onClick={()=>engine.current?.resetMount()}>重新采集</button>}
    {mountSaved&&!hasUpright&&<button className="button secondary compact" disabled={!canMount} onClick={()=>invoke('已恢复当前 IMU 的默认校准。','restoreCalibration')}>恢复默认校准</button>}
   </div>
   <p className="field-note" role="status">{mountHint}</p>
  </section>}
  <section className="panel real-controls"><div className="real-heading"><div><h2>飞控操作</h2></div><div className="real-actions"><button className="button secondary compact" disabled={!fresh||opBusy} onClick={()=>invoke('已切换到姿态模式。','setView','auto')}>姿态回中</button><button className="button secondary compact" disabled={!fresh||opBusy} onClick={()=>invoke('已切换到手动模式。','setView','manual')}>手动与行程</button></div></div>
   <div className="real-control-grid"><div><h3>姿态与 IMU</h3><p className="field-note">当前模式：{fresh?(attitude?'姿态回中':'手动与行程'):'等待设备'} · {mountSaved?'安装方向已按台架标定':`默认安装偏角 ${fresh?format(tele?.control?.mount_yaw_deg,1)+'°':'—'}`}</p>{fresh&&auto&&!armed&&!arming&&<p className="field-note" role="status">舵机正在根据实时姿态持续纠偏；电机尚未启动。</p>}
    <div className="real-actions"><button className="button secondary compact" disabled={!(fresh&&attitude&&!tele?.calibrating&&!outputActive&&!opBusy)} onClick={()=>invoke('正在校准，请保持竖直静止。','recalibrate')}>竖直静止校准</button><button className="button secondary compact" disabled={!(fresh&&!opBusy&&!outputActive&&!tele?.calibrating)} onClick={()=>invoke('已切换控制源，等待校准。','switchImuSource',tele?.control?.source_id===1?2:1)}>切换至 IMU{tele?.control?.source_id===1?'2':'1'}</button></div>
    <p className="field-note">IMU1：{fresh?sensor(tele?.imus?.[0]):'等待数据'}<br/>加速度 / 角速度：{fresh&&tele?.imus?.[0]?.valid?vector(tele.imus[0].a):'—'} g · {fresh&&tele?.imus?.[0]?.valid?vector(tele.imus[0].g,1):'—'} °/s<br/>IMU2：{fresh?sensor(tele?.imu2):'等待数据'}<br/>加速度 / 角速度：{fresh&&tele?.imu2?.valid?vector(tele.imu2.a_g):'—'} g · {fresh&&tele?.imu2?.valid?vector(tele.imu2.g_dps,1):'—'} °/s</p>
    <div className="real-actions"><button className="button primary compact" disabled={!(ready&&attitude&&world&&tele?.control?.mount_ready&&tele?.control?.tilt_valid&&!auto&&(!armed&&!arming||tele?.control?.auto_motor_allowed)&&!opBusy)} onClick={()=>invoke('姿态控制已启动。','startAutomatic')}>{snap?.autoThrottleWanted?'开始姿态控制 + 自动推力':'开始姿态控制'}</button><button className="button secondary compact" disabled={!(auto||snap?.autoFanWanted||snap?.autoThrottleWanted||armed||arming||snap?.operation==='auto'||snap?.operation==='auto-motor')} onClick={()=>invoke('自动控制已停止。','stopAutomatic')}>停止自动控制</button></div>
    <div className="target-tilt-control">
     <h4>持续保持目标倾角（相对竖直）</h4>
     <p className="field-note" role="status">设备目标：X {targetReadback?format(targetTilt?.[0],1):'—'}° · Y {targetReadback?format(targetTilt?.[1],1):'—'}° · 当前：X {format(currentX,1)}° · Y {format(currentY,1)}° · 偏差 ΔX/ΔY：{format(targetError?.[0],1)}° / {format(targetError?.[1],1)}°</p>
     <p className="field-note"><b>控制状态：</b>{targetStateText}{targetReadback&&fresh?` · ${targetModeLabel}`:''}{targetDirty?' · 有待应用的修改':''}</p>
     <div className="real-input-grid"><label>目标 X / °<input id="target-x" aria-label="目标 X 倾角" type="number" inputMode="decimal" min={-targetLimit} max={targetLimit} step="0.1" value={targetX} disabled={!canSetTarget} onChange={e=>{setTargetDirty(true);setTargetX(e.target.value);}}/></label><label>目标 Y / °<input id="target-y" aria-label="目标 Y 倾角" type="number" inputMode="decimal" min={-targetLimit} max={targetLimit} step="0.1" value={targetY} disabled={!canSetTarget} onChange={e=>{setTargetDirty(true);setTargetY(e.target.value);}}/></label></div>
     {!targetInputValid&&<p className="field-note target-input-error" role="alert">目标 X/Y 均须为 ±{targetLimit}° 内的数字。</p>}
     <div className="real-actions"><button className="button primary compact" disabled={!canSetTarget||!targetDirty||!targetInputValid} onClick={()=>void sendTarget()}>应用目标</button><button className="button secondary compact" disabled={!canSetTarget} onClick={()=>void sendTarget(0,0)}>目标归零 0°</button></div>
     <label className="check-field"><input id="tilt-throttle-enable" type="checkbox" checked={!!snap?.autoThrottleWanted} disabled={!(fresh&&attitude&&(snap?.autoThrottleWanted||(ready&&world&&!opBusy&&!outputActive&&!snap?.autoFanWanted&&tele?.control?.tilt_throttle)))} onChange={()=>invoke('自动推力许可已更新。','toggleTiltThrottle')}/> 目标误差联动自动推力</label>
     <p className="field-note">机体 X/Y 各限 ±{targetLimit}°，默认 0°。点击“应用目标”后由飞控按当前控制律持续追踪并保持；点击“目标归零 0°”可随时恢复竖直目标。停止自动控制或切换模式后设备目标清零。</p>
    </div>
   </div><div><h3>手动舵机</h3><div className="real-actions"><button className="button secondary compact" disabled={!(ready&&manual&&!servoOn&&!opBusy)} onClick={()=>{setServoX(180);setServoY(pitchCenterDeg);invoke('舵机已启用。','enableServos');}}>启用舵机</button><button className="button secondary compact" disabled={!(servoOn||snap?.operation==='servo')} onClick={()=>invoke('舵机已停止。','disableServos')}>停止舵机</button><button className="button secondary compact" disabled={!(manual&&ready&&servoOn)} onClick={()=>{setServoX(180);setServoY(pitchCenterDeg);invoke(lx824?`已发送舵机回中指令（俯仰实体 ${LX824_CENTER_DEG}°）。`:'已发送舵机回中指令。','centerServo');}}>机械回中</button></div>
    <label>方位 {format(servoX,1)}°<input id="servo-x" type="range" min={azMin} max={azMax} step="0.1" value={servoX} disabled={!(manual&&ready&&servoOn)} onChange={e=>{setServoX(Number(e.target.value));engine.current?.queueServo();}}/></label>
    <p className="field-note">方位刻度 180°～360° · {fresh?`设备回传有效范围 ${format(azimuthBounds[0],1)}°～${format(azimuthBounds[1],1)}°。`:'连接设备后读取有效范围。'}{fresh&&azimuthBounds[0]<179.9?'设备仍报告旧范围，需要编译并刷写 2.5.13 才能使自动控制采用半圈范围。':''}{lx824?` · 俯仰 LX-824 能力 0–240°、中位 ${LX824_CENTER_DEG}°；手动机械限位 ${format(manualElMin,1)}°～${format(manualElMax,1)}°；自动控制有效范围 ${format(elMinPhysical,1)}°～${format(elMaxPhysical,1)}°（逻辑 ${format(elMin,1)}°～${format(elMax,1)}°）。`:''}</p>
    <label>{lx824?`俯仰实体指令 ${format(servoY,1)}°（0–240°，中位 ${LX824_CENTER_DEG}°） · 相对中位 ${format(servoY-LX824_CENTER_DEG,1)}°`:`俯仰逻辑角 ${format(servoY,1)}° · 相对中位 ${format(servoY-135,1)}°`}<input id="servo-y" type="range" min={pitchControlMin} max={pitchControlMax} step="0.1" value={servoY} disabled={!(manual&&ready&&servoOn)} onChange={e=>{setServoY(Number(e.target.value));engine.current?.queueServo();}}/></label>
    <details className="context-help"><summary>俯仰刻度与机械端点</summary>{lx824?<p className="field-note">当前俯仰执行器为 LX-824 单线半双工总线舵机，GPIO5 只发送指令、不读取位置回传。手动滑块使用实体 0–240°（中位 120°，位置 0–1000，等效 500–2500 µs），范围为设备报告的机械限位 {format(manualElMin,1)}°～{format(manualElMax,1)}°；自动控制和 PID 仍用逻辑 0–270°（中位 135°，对应实体 120°），受安全范围 {format(elMinPhysical,1)}°～{format(elMaxPhysical,1)}°限制。界面显示最近指令，不能视为舵机编码器反馈。</p>:<p className="field-note">旧固件兼容：滑块沿用逻辑 0–270°（中位 135°）刻度且不再次放大。2.5.18 的非对称连杆修正由飞控输出层执行，绝对机械端点仍由设备限幅。{fresh?(Number.isFinite(pitchOutputRange)?`设备声明的实体俯仰范围：${format(pitchOutputRange,0)}°。`:'当前设备未声明实体俯仰范围。'):'连接设备后读取实体俯仰范围。'}</p>}</details>
   </div><div><h3>手动电机</h3><label><input id="prop-confirm" type="checkbox" checked={propConfirmed} onChange={e=>setPropConfirmed(e.target.checked)}/> 已拆除桨叶，可进行电机测试</label><label>速度指令 {motor}%<input id="motor-speed" type="range" min="0" max="100" value={motor} disabled={!(manual&&ready&&armed)} onChange={e=>{setMotor(Number(e.target.value));engine.current?.queueMotor();}}/></label>
    <div className="real-actions"><button className="button primary compact" disabled={!(ready&&manual&&propConfirmed&&!armed&&!arming&&!opBusy)} onClick={()=>invoke('电机已按当前速度启动。','startMotor')}>启动电机</button><button className="button secondary compact" disabled={!(armed||arming||tele?.outputs?.esc_signal_enabled||snap?.operation==='motor')} onClick={()=>invoke('电机已停止。','stopMotor')}>停止电机</button></div>
   </div><div><h3>姿态模式风扇</h3><label><input id="auto-motor-enable" type="checkbox" checked={!!snap?.autoFanWanted} disabled={!!snap?.autoThrottleWanted||!!tele?.control?.tilt_throttle?.enabled||!(fresh&&attitude&&((ready&&world&&!opBusy)||snap?.autoFanWanted))} onChange={()=>invoke('风扇许可已更新。','toggleAutoMotor')}/> 允许独立手动调速</label>
    <label>速度指令 {autoMotor}%<input id="auto-motor-speed" type="range" min="0" max="100" value={autoMotor} disabled={!!tele?.control?.tilt_throttle?.enabled||!(ready&&attitude&&tele?.control?.auto_motor_allowed&&snap?.autoFanWanted&&armed&&!opBusy)} onChange={e=>{setAutoMotor(Number(e.target.value));engine.current?.queueAutoMotor();}}/></label>
    <div className="real-actions"><button className="button primary compact" disabled={!!snap?.autoThrottleWanted||!!tele?.control?.tilt_throttle?.enabled||!(ready&&attitude&&world&&tele?.control?.auto_motor_allowed&&snap?.autoFanWanted&&!armed&&!arming&&!opBusy)} onClick={()=>invoke('风扇已启用。','startAutoMotor')}>启动风扇</button><button className="button secondary compact" disabled={!(attitude&&(armed||arming||snap?.operation==='auto-motor'))} onClick={()=>invoke('风扇已停止。','stopMotor')}>停止风扇</button></div>
   </div><div><h3>推力方向</h3>
    <p className="field-note">设备模式：{thrustDirection==='INTAKE'?'吸气（反向推力）':thrustDirection==='EXHAUST'?'喷气（正向推力）':thrustDirection===null&&fresh?'固件未报告':'—'} · 符号 {format(tele?.control?.thrust_sign,0)}</p>
    <label>扇叶安装 / 推力方向<select id="thrust-direction" value={thrustModeWanted} disabled={!canSetThrustDirection} onChange={e=>{setThrustDirty(true);setThrustModeWanted(e.target.value as 'EXHAUST'|'INTAKE');}}><option value="EXHAUST">喷气 · 正向推力</option><option value="INTAKE">吸气 · 反向推力</option></select></label>
    <div className="real-actions"><button className="button primary compact" disabled={!canSetThrustDirection||!thrustDirty} onClick={()=>void sendThrustDirection()}>应用推力方向</button></div>
    <p className="field-note">必须在全部输出停止时切换。该设置只改变控制计算中的推力符号，不反转电调或电机；请确认当前扇叶安装方向与所选模式一致。</p>
   </div><div><h3>GPIO7 配重舵机</h3>
    <p className="field-note">{!fresh?'连接设备后可调节配重。':!cgSupported?'当前设备未报告配重舵机能力。':`${cg.enabled?'已启用':'已停用'} · PWM 指令 ${format(cg.command_us,0)} µs · ${cg.direction>0?'增加脉宽':cg.direction<0?'减小脉宽':'保持位置'}`}</p>
    <div className="real-actions"><button className="button secondary compact" disabled={!canCg||cg?.enabled} onClick={()=>invoke('配重舵机已启用。','enableCgServo')}>启用配重舵机</button><button className="button secondary compact" disabled={!(fresh&&cg?.enabled&&!armed&&!arming)} onClick={()=>{cgPressed.current=false;invoke('配重舵机已停用。','disableCgServo');}}>停用配重舵机</button></div>
    <div className="real-actions">{([-1,1] as const).map(direction=><button key={direction} className="button secondary compact" style={{touchAction:'none'}} disabled={!canCg||!cg?.enabled}
     onPointerDown={e=>{if(e.button!==0)return;e.preventDefault();e.currentTarget.setPointerCapture(e.pointerId);cgStart(direction);}}
     onPointerUp={cgHold} onPointerCancel={cgHold} onLostPointerCapture={cgHold} onBlur={cgHold}
     onKeyDown={e=>{if(e.key===' '||e.key==='Enter'){e.preventDefault();if(!e.repeat)cgStart(direction);}}}
     onKeyUp={e=>{if(e.key===' '||e.key==='Enter'){e.preventDefault();cgHold();}}}>{direction<0?'按住减小脉宽':'按住增加脉宽'}</button>)}</div>
    <p className="field-note">按住调节，松开保持。范围 {format(cg?.min_us??500,0)}～{format(cg?.max_us??2000,0)} µs；电机解锁后禁止移动配重。这里显示指令脉宽，实际位置需实测。</p>
   </div></div>
   <details><summary>自动推力参数</summary><div className="real-input-grid">{throttleFields.map(([id,label,value])=><label key={id}>{label}<input id={id} type="number" defaultValue={value} step="0.01" disabled={opBusy||outputActive}/></label>)}</div><p className="field-note">设备回传：目标误差 {fresh?format(tele?.control?.tilt_throttle?.tilt_deg,1):'—'}° · 误差变化率 {fresh?format(tele?.control?.tilt_throttle?.rate_dps,1):'—'}°/s · 请求油门 {fresh?format(tele?.control?.tilt_throttle?.target_pct,1):'—'}% · 输出 {fresh?format(tele?.control?.tilt_throttle?.output_pct,1):'—'}%</p><button className="button secondary compact" disabled={!(armed||arming||snap?.autoThrottleWanted)} onClick={()=>invoke('电机已停止。','stopMotor')}>只停止电机</button><p className="field-note">自动推力与独立调速互斥；切换前先停止全部输出。</p></details>
   <details><summary>PID 与云台映射</summary><p className="field-note">当前控制律：{!fresh?'等待遥测':cascade?.enabled?'双环角速度 PID（PID 项单位 °）':tele?.control?.model_enabled===true?'模型换算（PID 项单位 °/s²）':tele?.control?.model_enabled===false?'角度 PID（PID 项单位 °）':'旧固件未报告'}。模型矩阵由固件配置，实物启用需要实测标定；模型模式的方向由矩阵决定。</p><table className="real-pid"><thead><tr><th>轴</th>{['P','I','D','输出'].map(label=><th key={label}>{label} / {fresh&&tele?.control?.model_enabled===true?'°/s²':'°'}</th>)}</tr></thead><tbody>{(['x','y'] as const).map(axis=><tr key={axis}><td>{axis.toUpperCase()}</td>{(['p_deg','i_deg','d_deg','output_deg'] as const).map(term=><td key={term}>{fresh?format((cascade?.enabled?cascade:tele?.control?.pid)?.[axis]?.[term]):'—'}</td>)}</tr>)}</tbody></table><form id="pid-form" onSubmit={e=>{e.preventDefault();void applyPid();}}><div className="real-input-grid">{pidFields.filter(([id])=>(!id.startsWith('trim-')||(tele?.control?.model_enabled===false&&Number.isFinite(tele.control?.pid?.trim_x_deg)))).map(([id,label])=><label key={id}>{label}<input id={id} type="number" step="0.01" value={pidValues[id]??0} onChange={e=>{setPidDirty(true);setPidValues(v=>({...v,[id]:Number(e.target.value)}));}}/></label>)}{(['x','y'] as const).map(axis=><label key={axis}>{axis.toUpperCase()} 修正方向<select id={'sign-'+axis} disabled={fresh&&tele?.control?.model_enabled===true} value={pidValues['sign-'+axis]??1} onChange={e=>{setPidDirty(true);setPidValues(v=>({...v,['sign-'+axis]:Number(e.target.value)}));}}><option value={1}>+1</option><option value={-1}>−1</option></select></label>)}</div><button className="button secondary compact" type="submit" disabled={!(fresh&&!outputActive&&!tele?.calibrating&&!opBusy&&tele?.control?.pid)}>应用 PID 与映射</button><p className="field-note">设备输出停止后应用；以设备回传确认结果，重启后恢复固件默认。</p></form></details>
   <CompensationPanel fresh={fresh} locked={outputActive||opBusy} packet={tele}
    apply={async settings=>{if(!engine.current)throw new Error('控制代码尚未加载。');return engine.current.configureCompensation(settings);}}/>
  </section>
  <CgEstimatePanel fresh={fresh} online={connected} estimate={cgEstimate} nominalOnly/>
  <section id="cascade-panel" className="panel phase-lead-controls"><h2>双环 PID</h2>

   <label className="check-field"><input id="cascade-enabled" type="checkbox" checked={cascadeEnabled} disabled={!canConfigureCascade} onChange={e=>{cascadeDirtyRef.current=true;setCascadeEnabled(e.target.checked);setCascadeDirty(true);}}/> 启用角度＋角速度双环（关闭后使用原单环）</label>
   <div className="real-input-grid">{cascadeFields.map(([key,label,min,max])=><label key={key}>{label}<input id={'cascade-'+key} type="number" step="0.001" min={min} max={max} value={cascadeValues[key]??0} disabled={!canConfigureCascade} onChange={e=>{cascadeDirtyRef.current=true;setCascadeValues(v=>({...v,[key]:Number(e.target.value)}));setCascadeDirty(true);}}/></label>)}</div>
   <button className="button secondary compact" disabled={!canConfigureCascade} onClick={()=>void applyCascade()}>应用双环 PID</button>
   <p id="cascade-readback" className="field-note">设备回读：{!fresh?'等待连接':!cascade?'当前固件未提供，请更新到 2.5.24':`${cascade.enabled?'双环已启用':'原单环'} · ${cascade.active?'运行中':'未运行'} · 外环 X/Y ${format(cascade.angle_kp_x)}/${format(cascade.angle_kp_y)} s⁻¹ · 速度上限 ${format(cascade.max_rate_dps)}°/s`}{cascadeDirty?' · 有待应用的修改':''}</p>
   <table className="real-pid"><thead><tr><th>轴</th><th>目标 °/s</th><th>测量 °/s</th><th>P / °</th><th>I / °</th><th>D / °</th><th>输出 / °</th></tr></thead><tbody>{(['x','y'] as const).map((axis,k)=><tr key={axis}><td>{axis.toUpperCase()}</td><td>{fresh?format(cascade?.target_rate_dps?.[k]):'—'}</td><td>{fresh?format(cascade?.measured_rate_dps?.[k]):'—'}</td>{(['p_deg','i_deg','d_deg','output_deg'] as const).map(term=><td key={term}>{fresh?format(cascade?.[axis]?.[term]):'—'}</td>)}</tr>)}</tbody></table>
   <details className="context-help"><summary>双环参数与适用范围</summary><p className="field-note">默认关闭；外环 P=2，内环 P=0.3、I=D=0，速度上限 20°/s。参数仅本次运行有效，重启恢复默认。双环使用约 100 Hz 控制周期，IMU 超过 50 ms 无新数据会停止输出。双环与模型换算、推力力矩模式互斥；“PID 与云台映射”中的六项单环增益在双环期间不参与计算，映射与限幅仍生效。超前反馈如启用则作用于外环 P。IMU 偏移仍会影响控制，初始参数尚未实物整定。</p></details>
  </section>
  <ReachableTorquePanel packet={tele} fresh={fresh} locked={outputActive||opBusy} ready={ready&&world} apply={async(method,settings)=>{if(!engine.current)throw new Error('控制代码尚未加载。');return engine.current[method](...(settings===undefined?[]:[settings]));}}/>
  <section id="phase-lead-panel" className="panel phase-lead-controls"><h2>超前相位反馈</h2>
   <label className="check-field"><input id="phase-lead-enabled" type="checkbox" checked={leadEnabled} disabled={!(fresh&&attitude&&tele?.control?.phase_lead&&!outputActive&&!opBusy&&!tele?.calibrating)} onChange={e=>{setLeadEnabled(e.target.checked);setLeadDirty(true);}}/> 启用两轴角度比例反馈超前</label>
   <div className="real-input-grid"><label>零点时间 Tz / ms<input id="phase-lead-zero" type="number" min="5" max="500" step="1" value={leadZero} disabled={outputActive||opBusy} onChange={e=>{setLeadZero(Number(e.target.value));setLeadDirty(true);}}/></label><label>极点时间 Tp / ms<input id="phase-lead-pole" type="number" min="5" max="500" step="1" value={leadPole} disabled={outputActive||opBusy} onChange={e=>{setLeadPole(Number(e.target.value));setLeadDirty(true);}}/></label></div>
   <button className="button secondary compact" disabled={!(fresh&&attitude&&tele?.control?.phase_lead&&!outputActive&&!opBusy&&!tele?.calibrating)} onClick={()=>void applyPhaseLead()}>应用超前反馈</button>
   <details className="context-help"><summary>滤波公式与参数范围</summary><p className="field-note">H(s)=(1+Tz·s)/(1+Tp·s)，5 ≤ Tp ≤ Tz ≤ 500 ms，Tz/Tp ≤ 4。只作用于 P 支路，I 和 D 保持原输入。实际姿态与目标曲线保持原含义。初始 80/40 ms，重启默认关闭，参数仅本次会话有效。</p></details>
   <p id="phase-lead-readback" className="field-note">设备回读：{!fresh?'等待连接':!tele?.control?.phase_lead?'当前固件未提供，请更新到 2.5.23':`${tele.control.phase_lead.enabled?'已启用':'已关闭'} · ${format(tele.control.phase_lead.zero_ms,0)}/${format(tele.control.phase_lead.pole_ms,0)} ms · X/Y 超前量 ${format(tele.control.phase_lead.offset_deg?.[0])}° / ${format(tele.control.phase_lead.offset_deg?.[1])}°`}{leadDirty?' · 有待应用的修改':''}</p>
  </section>
  <section className="panel real-records"><div className="real-heading"><div><h2>真实数据记录</h2><p>JSONL · 完整遥测　CSV · 常用字段</p></div></div>{records.length?<div className="real-record-list">{records.map(r=><div key={r.id}><span><b>{r.id}</b><small>{r.transport.toUpperCase()} · {r.count} 帧 · {r.status==='recording'?'采集中':r.status==='stopped'?'已结束':r.status==='disconnected'?'连接中断':r.status}</small></span><div><button className="text-button" disabled={connected||recording||snap?.connecting||busy||!r.count||r.status==='recording'} title={connected?'断开连接后在 IDE 打开记录':'在 IDE 回放'} onClick={()=>replay(r.id)}>IDE 回放</button><a href={`/api/real/records/${encodeURIComponent(r.id)}/jsonl`}><Download size={13}/> JSONL</a><a href={`/api/real/records/${encodeURIComponent(r.id)}/csv`}><Download size={13}/> CSV</a></div></div>)}</div>:<p className="field-note">尚无真实采集记录。</p>}</section>
 </div>;
}
