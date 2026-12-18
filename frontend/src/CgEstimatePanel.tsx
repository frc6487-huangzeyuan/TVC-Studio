import {useEffect,useState} from 'react';
import type {CgEstimate} from './types';
import './cg-estimate.css';

type Tone='live'|'held'|'pending'|'offline'|'error';

const reading=(v:unknown)=>{
 const numeric=typeof v==='number'&&Number.isFinite(v);
 // 避免显示“-0.000 mm”，其余仍保持与接口一致的 0.001 mm 分辨率。
 const value=numeric&&Math.abs(v)<0.0005?0:v;
 return {text:numeric?(value as number).toFixed(3):'—',unit:numeric?'mm':''};
};

const fullValue=(v:unknown)=>{const r=reading(v);return r.unit?`${r.text} ${r.unit}`:r.text;};

const hasReading=(shown:CgEstimate|null)=>typeof shown?.x_mm==='number'&&Number.isFinite(shown.x_mm)
 ||typeof shown?.y_mm==='number'&&Number.isFinite(shown.y_mm);

/**
 * 区分实时有效值、冻结保持值和记录回放，避免把离线或历史数据写成“正在更新”。
 * fresh 表示当前确认为实时遥测；online 仅表示采集链路已连接，不等于估算有效。
 */
const viewState=(shown:CgEstimate|null,fresh:boolean,online:boolean|undefined,compact:boolean,hasValue:boolean):{label:string;tone:Tone}=>{
 if(online===false)return hasValue?{label:'遥测未连接 · 显示最近结果',tone:'offline'}:{label:'遥测未连接',tone:'offline'};
 if(!fresh){
  if(online===true)return hasValue?{label:'等待最新遥测 · 保留最近结果',tone:'held'}:{label:'已连接 · 等待估算结果',tone:'pending'};
  if(compact)return hasValue?{label:'无实时遥测 · 保留最近结果',tone:'offline'}:{label:'等待实验遥测',tone:'offline'};
  return hasValue?{label:'记录中的估算结果',tone:'held'}:{label:'记录中无估算结果',tone:'offline'};
 }
 if(!shown)return {label:compact?'等待估算结果':'待接收估算结果',tone:'pending'};
 if(shown.valid){
  if(shown.frozen)return {label:'已冻结 · 最近有效值',tone:'held'};
  if(compact||online===true)return {label:'实时更新中',tone:'live'};
  return {label:'记录中的有效估计',tone:'live'};
 }
 if(shown.available===false)return {label:'估算不可用',tone:'error'};
 if(shown.frozen&&hasValue)return {label:'已冻结 · 保持最近有效值',tone:'held'};
 if(shown.state==='stabilizing'||shown.state==='calibrating'||shown.state==='collecting')return {label:'正在建立准静态基线',tone:'pending'};
 if(shown.state==='uncalibrated')return {label:'待标定 · 名义模型与舵机几何不匹配',tone:'held'};
 if(shown.state==='frozen_dynamic'||shown.state==='frozen_limited'||shown.state==='frozen_insufficient_thrust')return {label:'观测不足 · 尚未获得有效值',tone:'pending'};
 return {label:'暂无可信估计',tone:'pending'};
};

export default function CgEstimatePanel({estimate,fresh,online,compact=false,nominalOnly=false}:{estimate?:CgEstimate|null;fresh:boolean;online?:boolean;compact?:boolean;nominalOnly?:boolean}){
 const e=estimate??null;
 const [server,setServer]=useState<CgEstimate|null>(null);
 useEffect(()=>{
  // 紧凑模式只显示调用方明确传入的当前帧；不能用设备状态接口为缺失字段补值。
  if(compact||e||online!==undefined)return;
  let stop=false;
  fetch('/api/cg-estimate/status',{cache:'no-store'}).then(r=>r.json()).then(v=>{if(!stop)setServer(v);}).catch(()=>{});
  return()=>{stop=true;};
 },[e,online,compact]);
 const shown=compact?e:e??server;
 const present=hasReading(shown);
 const state=viewState(shown,fresh,online,compact,present);
 const explanation=shown?.reason||shown?.detail||'';
 const x=reading(shown?.x_mm);
 const y=reading(shown?.y_mm);
 // 数值被保留展示但不再实时有效时，用虚线边框和状态标记共同提示，避免误读为实时值。
 const heldValue=present&&(!fresh||!shown?.valid||!!shown?.frozen)&&state.tone!=='live';
 const windowSeconds=typeof shown?.window_s==='number'&&Number.isFinite(shown.window_s)?shown.window_s.toFixed(1)+' s':'—';

 if(!compact)return <section id="cg-estimate-panel" className="panel phase-lead-controls" aria-label="总装水平等效重心偏移估计">
  <h2>总装水平等效重心偏移估计（相对首次无偏移稳态）</h2>
  <p className="field-note">配重舵机只模拟外来重力偏移。估计使用 IMU、油门及云台自身输出与冻结名义模型，不读取配重舵机指令、位置、云台物理角度真值、仿真真值或真实重心。输出是完整活动总装的相对水平等效偏移，不是配平角或单个刚体位移。</p>
  <div className="real-input-grid"><label>总装等效 X 偏移<b aria-label="相对首次稳态总装等效重心X偏移">{fullValue(shown?.x_mm)}</b></label><label>总装等效 Y 偏移<b aria-label="相对首次稳态总装等效重心Y偏移">{fullValue(shown?.y_mm)}</b></label></div>
  <p id="cg-estimate-status" className="field-note" role="status">状态：{state.label}{explanation&&<span> · {explanation}</span>}</p>
  <p className="field-note">近静态有效窗口 {windowSeconds} · 名义模型与舵机几何 {shown?.calibrated?'匹配':'未匹配或缺失'} · 推力曲线为名义值，未经实物标定{nominalOnly?'；当前为实物遥测的未标定模型估计':''}。动态、饱和或缺参数时冻结最近有效值并说明原因。</p>
 </section>;

 return <div className="cg-estimate-compact" data-tone={state.tone} aria-label="总装水平等效重心偏移估计">
  <header className="cg-compact-head">
   <div>
    <h2>水平等效重心偏移</h2>
    <p>相对首次稳态 · 总装等效</p>
   </div>
   <span className="cg-state-pill" role="status" aria-live="polite"><i aria-hidden="true"/>{state.label}</span>
  </header>
  <div className="cg-compact-values">
   <div className="cg-readout" data-axis="x" data-held={heldValue||undefined} data-empty={!x.unit||undefined}>
    <span className="cg-axis">X 偏移</span>
    <div className="cg-readout-value"><strong aria-label="相对首次稳态总装等效重心X偏移">{x.text}</strong>{x.unit&&<small>{x.unit}</small>}</div>
   </div>
   <div className="cg-readout" data-axis="y" data-held={heldValue||undefined} data-empty={!y.unit||undefined}>
    <span className="cg-axis">Y 偏移</span>
    <div className="cg-readout-value"><strong aria-label="相对首次稳态总装等效重心Y偏移">{y.text}</strong>{y.unit&&<small>{y.unit}</small>}</div>
   </div>
  </div>
  {explanation&&<p className="cg-compact-reason">{explanation}</p>}
  <details className="cg-compact-details">
   <summary>估算说明与模型边界</summary>
   <div className="cg-compact-help">
    <p>配重舵机只模拟外来重力偏移。估计只使用 IMU、油门、云台自身输出与冻结名义模型，不读取配重舵机指令、位置、云台物理角度真值、仿真真值或真实重心。</p>
    <p>数值是完整活动总装相对首次稳态的水平等效偏移，不是配平角或单个刚体位移。动态、控制饱和或缺参数时冻结最近有效值并说明原因。</p>
    <dl>
     <div><dt>近静态有效窗口</dt><dd>{windowSeconds}</dd></div>
     <div><dt>名义模型与舵机几何</dt><dd>{shown?.calibrated?'匹配':'未匹配或缺失'}</dd></div>
    </dl>
    <p>推力曲线与模型为名义值，未经实物标定{nominalOnly?'；当前为实物遥测的未标定模型估计':''}。</p>
   </div>
  </details>
 </div>;
}
