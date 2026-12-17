import {useEffect,useRef,useState} from 'react';

const defaults:Record<string,number>={gain:.2,limit_deg:4,deadband_deg:.8,leak_per_s:.05,rate_limit_dps:.5};
const fields:[string,string,string,number][]=[
 ['gain','补偿学习增益','1/s',.01],['limit_deg','补偿幅值上限','°',.1],['deadband_deg','补偿死区','°',.1],
 ['filter_ms','补偿滤波','ms',10],['leak_per_s','补偿泄漏','1/s',.01],['rate_limit_dps','补偿变化限速','°/s',.01],
];
const f=(v:any,d=3)=>Number.isFinite(v)?Number(v).toFixed(d):'—';
export default function CompensationPanel({packet,fresh,locked,apply}:{packet:any;fresh:boolean;locked:boolean;apply:(settings:any)=>Promise<any>}){
 const comp=packet?.control?.compensation;
 const canEdit=!!(fresh&&comp&&packet.operating_mode==='ATTITUDE'&&!locked&&!packet.calibrating&&
  !packet.control?.model_enabled&&!packet.control?.cascade?.enabled&&!packet.control?.thrust_torque?.active);
 const [enabled,setEnabled]=useState(false),[values,setValues]=useState(defaults),[changed,setChanged]=useState(false),[pending,setPending]=useState(false);
 const [error,setError]=useState(''),[notice,setNotice]=useState('');const dirty=useRef(false);
 useEffect(()=>{if(!fresh||!comp||dirty.current)return;setEnabled(comp.enabled===true);
  setValues(v=>Object.fromEntries(Object.keys(defaults).map(k=>[k,Number.isFinite(comp[k])?comp[k]:v[k]])));},[fresh,comp,packet?.config_rev]);
 useEffect(()=>{if(comp?.enabled===false&&!dirty.current)setEnabled(false);},[comp?.enabled]);
 const submit=async()=>{setPending(true);setError('');setNotice('');
  try{const payload=enabled?{enabled, ...values}:{enabled:false};await apply(payload);dirty.current=false;setChanged(false);setNotice(enabled?'设备已回读确认补偿回正参数。':'设备已确认关闭补偿回正。');}
  catch(e){setError(e instanceof Error?e.message:String(e));}finally{setPending(false);}};
 return <section id="compensation-panel" className="panel phase-lead-controls"><h2>重心偏移补偿回正（普通 PID）</h2>
  <p className="field-note">在普通单环 PID 与已有 X/Y 配平上叠加慢速等效配平估计；不读取配重舵机指令、位置或真值。模型换算、双环、推力力矩模式互斥。</p>
  <label className="check-field"><input id="compensation-enabled" type="checkbox" checked={enabled} disabled={!canEdit||pending} onChange={e=>{dirty.current=true;setChanged(true);setEnabled(e.target.checked);}}/> 启用重心偏移补偿回正</label>
  <div className="real-input-grid">{fields.map(([key,label,unit,step])=><label key={key}>{label} / {unit}<input id={'compensation-'+key} type="number" step={step} value={values[key]??0} disabled={!canEdit||pending||!enabled} onChange={e=>{dirty.current=true;setChanged(true);setValues(v=>({...v,[key]:Number(e.target.value)}));}}/></label>)}</div>
  <div className="real-actions"><button className="button primary compact" disabled={!canEdit||pending} onClick={()=>void submit()}>应用补偿回正</button></div>
  <p id="compensation-readback" className="field-note">设备回读：{!fresh?'等待连接':!comp?'当前固件未提供，请更新到支持补偿的 2.5.26':`${comp.enabled?'已启用':'已关闭'} · ${comp.active?'学习中':'未激活'} · 估计 X/Y ${f(comp.estimate_deg?.[0])}° / ${f(comp.estimate_deg?.[1])}°`}{changed?' · 有待应用的修改':''}</p>
  <p className="field-note">参数仅本次会话有效；配置改变、复位或停机后估计清零。估计是等效配平角，不是实际重心坐标；实物效果需另行验证。</p>
  {error&&<p className="real-error" role="alert">{error}</p>}{notice&&<p className="field-note" role="status">{notice}</p>}
 </section>;
}
