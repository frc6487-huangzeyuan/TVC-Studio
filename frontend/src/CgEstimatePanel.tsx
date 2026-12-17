import {type ReactNode,useEffect,useState} from 'react';
import type {CgEstimate} from './types';
const f=(v:unknown)=>typeof v==='number'&&Number.isFinite(v)?v.toFixed(3)+' mm':'—';
const stateLabel=(shown:CgEstimate|null,fresh:boolean,online?:boolean)=>{
 if(!fresh&&!online)return '遥测未连接';
 if(!shown)return '待接收估算结果';
 if(shown.valid)return shown.frozen?'冻结最近一次有效值':'正在更新';
 if(shown.available===false)return '估算不可用';
 if(shown.frozen&&shown.x_mm!=null)return '已冻结最近有效值';
 if(shown.state==='stabilizing'||shown.state==='calibrating'||shown.state==='collecting')return '正在稳定并建立准静态基线';
 if(shown.state==='uncalibrated')return '名义模型与舵机标定不匹配';
 if(shown.state==='frozen_dynamic'||shown.state==='frozen_limited'||shown.state==='frozen_insufficient_thrust')return '准静态观测不足，尚未获得有效值';
 return '暂无可信估计';
};
export default function CgEstimatePanel({estimate,fresh,online,compact=false,nominalOnly=false}:{estimate?:CgEstimate|null;fresh:boolean;online?:boolean;compact?:boolean;nominalOnly?:boolean}){
 const e=estimate??null;
 const [server,setServer]=useState<CgEstimate|null>(null);
 useEffect(()=>{if(e||online!==undefined)return;let stop=false;fetch('/api/cg-estimate/status',{cache:'no-store'}).then(r=>r.json()).then(v=>{if(!stop)setServer(v);}).catch(()=>{});return()=>{stop=true;};},[e,online]);
 const shown=e??server;
 const state=stateLabel(shown,fresh,online);
 const Tag=compact?'div':'section';
 const extras:ReactNode=shown?.reason?<span> · {shown.reason}</span>:shown?.detail?<span> · {shown.detail}</span>:null;
 return <Tag id={compact?undefined:'cg-estimate-panel'} className={compact?'cg-estimate-compact':'panel phase-lead-controls'} aria-label="总装水平等效重心偏移估计">
  <h2>{compact?'总装水平等效重心偏移（相对首次稳态）':'总装水平等效重心偏移估计（相对首次无偏移稳态）'}</h2>
  <p className="field-note">配重舵机只模拟外来重力偏移。估计使用 IMU、油门及云台自身输出与冻结名义模型，不读取配重舵机指令、位置、云台物理角度真值、仿真真值或真实重心。输出是完整活动总装的相对水平等效偏移，不是配平角或单个刚体位移。</p>
  <div className="real-input-grid"><label>总装等效 X 偏移<b aria-label="相对首次稳态总装等效重心X偏移">{f(shown?.x_mm)}</b></label><label>总装等效 Y 偏移<b aria-label="相对首次稳态总装等效重心Y偏移">{f(shown?.y_mm)}</b></label></div>
  <p id={compact?undefined:'cg-estimate-status'} className="field-note" role="status">状态：{state}{extras}</p>
  {!compact&&<p className="field-note">近静态有效窗口 {typeof shown?.window_s==='number'?shown.window_s.toFixed(1)+' s':'—'} · 名义模型与舵机几何 {shown?.calibrated?'匹配':'未匹配或缺失'} · 推力曲线为名义值，未经实物标定{nominalOnly?'；当前为实物遥测的未标定模型估计':''}。动态、饱和或缺参数时冻结最近有效值并说明原因。</p>}
 </Tag>;
}
