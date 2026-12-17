import {useEffect,useRef,useState} from 'react';

const defaults:Record<string,number>={mode:0,inertia_x:0,inertia_y:0,disturbance_limit_nm:0,observer_ms:150,horizon_ms:120,servo_ms:60,motor_ms:80,servo_speed_dps:180};
const torqueDefaults:Record<string,number>={full_torque_nm:0,base_pct:25,max_pct:60,kp_x:0,ki_x:0,kd_x:0,kp_y:0,ki_y:0,kd_y:0};
const fields:[string,string,number][]=[['inertia_x','X 实测等效惯量 / kg·m²',.000001],['inertia_y','Y 实测等效惯量 / kg·m²',.000001],['disturbance_limit_nm','扰动估计幅值上限 / N·m',.001],['observer_ms','观测时间常数 / ms',1],['horizon_ms','预测时长 / ms',10],['servo_ms','舵机响应时间常数 / ms',1],['motor_ms','推力响应时间常数 / ms',1],['servo_speed_dps','舵机指令等效速度 / °/s',1]];
const torqueFields:[string,string][]=[['full_torque_nm','满油门实测推力×力臂 / N·m'],['base_pct','基础油门 / %'],['max_pct','油门上限 / %'],['kp_x','X 力矩 Kp'],['ki_x','X 力矩 Ki'],['kd_x','X 力矩 Kd'],['kp_y','Y 力矩 Kp'],['ki_y','Y 力矩 Ki'],['kd_y','Y 力矩 Kd']];
const names=['关闭：原力矩分配','仅扰动补偿：对照','扰动补偿＋短时方向选择'];
const vector=(v:any)=>Array.isArray(v)?v.map(x=>Number.isFinite(x)?x.toFixed(4):'—').join(' / '):'—';
type Props={packet:any;fresh:boolean;locked:boolean;ready:boolean;apply:(method:string,settings?:any)=>Promise<any>};
export default function ReachableTorquePanel({packet,fresh,locked,ready,apply}:Props){
 const torque=packet?.control?.thrust_torque,actual=torque?.reachable;
 const canEdit=!!(fresh&&actual&&packet.operating_mode==='ATTITUDE'&&!locked&&!packet.calibrating);
 const [values,setValues]=useState(defaults),[torqueValues,setTorqueValues]=useState(torqueDefaults);
 const dirty=useRef(false),torqueDirty=useRef(false);
 const [changed,setChanged]=useState(false),[pending,setPending]=useState(false),[error,setError]=useState(''),[notice,setNotice]=useState('');
 useEffect(()=>{if(!fresh||!actual||dirty.current)return;setValues(Object.fromEntries(Object.keys(defaults).map(k=>[k,actual[k]])));},[fresh,actual]);
 useEffect(()=>{if(!fresh||!actual||torqueDirty.current)return;setTorqueValues(Object.fromEntries(Object.keys(torqueDefaults).map(k=>[k,torque[k]])));},[fresh,torque,actual]);
 const run=async(method:string,settings?:any)=>{setPending(true);setError('');setNotice('');try{await apply(method,settings);if(method==='configureReachableTorque'){dirty.current=false;setChanged(false);}if(method==='configureTorque')torqueDirty.current=false;setNotice(method==='startTorque'?'设备已确认力矩模式运行。':method==='stopAutomatic'?'设备已确认停止。':'设备已回读确认参数。');}catch(e){setError(e instanceof Error?e.message:String(e));}finally{setPending(false);}};
 return <section id="reachable-torque-panel" className="panel phase-lead-controls"><h2>短时可达力矩 · 实验算法</h2>
  <p className="field-note">仅用于推力力矩稳姿。重心舵机作为独立扰动源，其指令不参与补偿。默认关闭；普通单环和双环控制保持各自算法。</p>
  <details><summary>力矩模式参数</summary><div className="real-input-grid">{torqueFields.map(([k,label])=><label key={k}>{label}<input id={'torque-'+k} type="number" step="0.001" value={torqueValues[k]??0} disabled={!canEdit||pending} onChange={e=>{torqueDirty.current=true;setTorqueValues(v=>({...v,[k]:Number(e.target.value)}));}}/></label>)}</div><button className="button secondary compact" disabled={!canEdit||pending} onClick={()=>void run('configureTorque',torqueValues)}>应用力矩参数</button><details className="context-help"><summary>模型与标定说明</summary><p className="field-note">沿用现有力矩控制器及推力平方模型，保留设备已有配平与重力系数。惯量、推力和执行器响应需要实测；此处没有填入仿真标定值。</p></details></details>
  <label>对照方式<select id="reachable-mode" value={values.mode} disabled={!canEdit||pending} onChange={e=>{dirty.current=true;setChanged(true);setValues(v=>({...v,mode:Number(e.target.value)}));}}>{names.map((name,k)=><option key={k} value={k}>{name}</option>)}</select></label>
  <div className="real-input-grid">{fields.map(([k,label,step])=><label key={k}>{label}<input id={'reachable-'+k} type="number" step={step} value={values[k]??0} disabled={!canEdit||pending} onChange={e=>{dirty.current=true;setChanged(true);setValues(v=>({...v,[k]:Number(e.target.value)}));}}/></label>)}</div>
  <button className="button secondary compact" disabled={!canEdit||pending} onClick={()=>void run('configureReachableTorque',values)}>应用实验参数</button>
  <p id="reachable-readback" className="field-note">设备回读：{!fresh?'等待连接':!actual?'当前固件未提供，请更新到 2.5.25':`${names[actual.mode]??'未知模式'} · ${actual.active?'运行中':'未运行'} · 预测 ${actual.horizon_ms} ms`}{changed?' · 有待应用的修改':''}</p>
  <p className="field-note">X/Y 扰动估计 {fresh?vector(actual?.disturbance_nm):'—'} N·m；补偿需求 {fresh?vector(actual?.compensation_nm):'—'} N·m。{actual?.observer_clipped?'估计已触及幅值上限。':''}</p>
  <p className="field-note">候选 {fresh?actual?.candidates??0:0}；预测代价 {fresh?Number(actual?.score??0).toFixed(3):'—'} / 原策略 {fresh?Number(actual?.baseline_score??0).toFixed(3):'—'} · 模型估计</p>
  <div className="real-actions"><button className="button primary compact" disabled={!canEdit||pending||!ready||!torque?.configured||packet?.control?.cascade?.enabled} onClick={()=>void run('startTorque')}>启动力矩稳姿</button><button className="button secondary compact" disabled={!fresh} onClick={()=>void run('stopAutomatic')}>停止力矩稳姿</button></div>
  <p className="field-note">启用需要先应用有效力矩参数及实测惯量。参数仅本次会话有效，重启关闭实验。舵机速度按协议指令等效角度表示，PWM 不能代替实测轴角。停止会清空观测和预测状态。</p>
  {error&&<p className="real-error" role="alert">{error}</p>}{notice&&<p className="field-note">{notice}</p>}
 </section>;
}
