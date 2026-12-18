import {useEffect, useState} from 'react';
import {ArrowLeftRight,CircleAlert,LoaderCircle,RefreshCw} from 'lucide-react';
import IdeCompare,{type IdeRun} from './IdeCompare';
import type {Summary} from './types';
import './record-compare.css';

type ComparisonSummary=Summary&{
 cg_compensation_enabled?:boolean|null;
 control_law?:'pid'|'model'|string|null;
 elevation_bus_final?:unknown;
};

type LoadState={id:string;run:IdeRun|null;loading:boolean;error:string};
type Tone='good'|'warn'|'neutral';
type ConditionRow={key:string;label:string;base:string;test:string;important:boolean};
type MetricKey='peak_tilt_deg'|'rms_tilt_deg'|'final_tilt_deg'|'settling_time_s'|'limited_pct';

const metrics:{key:MetricKey;label:string;unit:string;digits:number}[]=[
 {key:'peak_tilt_deg',label:'峰值误差',unit:'°',digits:2},
 {key:'rms_tilt_deg',label:'误差 RMS',unit:'°',digits:2},
 {key:'final_tilt_deg',label:'末态误差',unit:'°',digits:2},
 {key:'settling_time_s',label:'进入 ±2° 并保持',unit:'s',digits:2},
 {key:'limited_pct',label:'输出受限占比',unit:'%',digits:2},
];

const statusText:Record<string,string>={completed:'已完成',stopped:'已停止',failed:'未稳定',error:'执行错误',running:'运行中',paused:'已暂停'};

async function requestRun(id:string,signal:AbortSignal){
 const response=await fetch('/api/runs/'+encodeURIComponent(id),{signal});
 const payload=await response.json().catch(()=>null);
 if(!response.ok){
  const detail=payload&&typeof payload==='object'&&'detail' in payload?payload.detail:null;
  throw new Error(typeof detail==='string'?detail:'读取记录失败（HTTP '+response.status+'）');
 }
 return payload as IdeRun;
}

/** 用 id 绑定每次请求的结果；即使旧请求没有及时取消，也不会写入当前槽位。 */
function useRun(id:string,attempt:number):LoadState{
 const [state,setState]=useState<LoadState>({id:'',run:null,loading:false,error:''});
 useEffect(()=>{
  if(!id){setState({id:'',run:null,loading:false,error:''});return;}
  const controller=new AbortController();
  setState({id,run:null,loading:true,error:''});
  requestRun(id,controller.signal).then(run=>{
   if(!controller.signal.aborted)setState({id,run,loading:false,error:''});
  }).catch((e:unknown)=>{
   if(controller.signal.aborted)return;
   setState({id,run:null,loading:false,error:e instanceof Error?e.message:'读取记录失败'});
  });
  return()=>controller.abort();
 },[id,attempt]);
 return state.id===id?state:{id,run:null,loading:!!id,error:''};
}

function summaryExtra(summary:Summary){return summary as ComparisonSummary;}
function runConfig(run?:IdeRun|null){return run?.run?.config as unknown as Record<string,unknown>|undefined;}

function compensationOf(run?:IdeRun|null,summary?:Summary):boolean|null{
 const config=runConfig(run);
 if(typeof config?.cg_compensation_enabled==='boolean')return config.cg_compensation_enabled;
 const value=summary?summaryExtra(summary).cg_compensation_enabled:undefined;
 return typeof value==='boolean'?value:null;
}

function controlLawOf(run?:IdeRun|null,summary?:Summary):string|null{
 const effective=summary?summaryExtra(summary).control_law:undefined;
 if(effective==='pid'||effective==='model')return effective;
 const configured=runConfig(run)?.control_law;
 return configured==='pid'||configured==='model'?configured:null;
}

function controlLawLabel(value:string|null){
 if(value==='model')return '模型换算';
 if(value==='pid')return '角度 PID';
 return '控制律未注明';
}

/** LX-824 以实际串口总线帧为证；明确是 tvc-sil 且没有总线遥测的旧记录才是旧 PWM。 */
function protocolOf(run?:IdeRun|null,summary?:Summary):'lx824'|'pwm'|'unknown'{
 const busSummary=summary?summaryExtra(summary).elevation_bus_final:undefined;
 const busFinal=run?summaryExtra(run.summary).elevation_bus_final:undefined;
 const busFrames=run?.telemetry?.some(frame=>{
  const value=(frame as unknown as Record<string,unknown>).elevation_bus;
  return value!==undefined&&value!==null;
 });
 if(busSummary||busFinal||busFrames)return 'lx824';
 if(run?.run?.build?.adapter==='tvc-sil')return 'pwm';
 return 'unknown';
}

function protocolLabel(protocol:'lx824'|'pwm'|'unknown'){
 if(protocol==='lx824')return 'LX-824 总线';
 if(protocol==='pwm')return '旧 PWM';
 return '舵机协议未注明';
}

function compensationLabel(value:boolean|null){
 if(value===true)return '补偿回正 开启';
 if(value===false)return '补偿回正 关闭';
 return '补偿状态未注明';
}

function summaryProtocol(summary:Summary):'lx824'|'unknown'{
 return summaryExtra(summary).elevation_bus_final?'lx824':'unknown';
}

function optionLabel(summary:Summary){
 const compensation=compensationOf(null,summary);
 const protocol=summaryProtocol(summary);
 return [summary.created_at,summary.id.slice(-5),compensationLabel(compensation),protocol==='lx824'?'LX-824':null].filter(Boolean).join(' · ');
}

function numberText(value:unknown,digits=2){
 return typeof value==='number'&&Number.isFinite(value)?String(Number(value.toFixed(digits))):'—';
}

function fixed(value:unknown,digits=2){
 return typeof value==='number'&&Number.isFinite(value)?value.toFixed(digits):'—';
}

function stableValue(value:unknown):string{
 if(Array.isArray(value))return '['+value.map(stableValue).join(',')+']';
 if(value&&typeof value==='object')return '{'+Object.keys(value as object).sort().map(key=>JSON.stringify(key)+':'+stableValue((value as Record<string,unknown>)[key])).join(',')+'}';
 return JSON.stringify(value)??'undefined';
}

function hasAny(config:Record<string,unknown>,keys:string[]){
 return keys.some(key=>config[key]!==undefined);
}

function buildRows(base:IdeRun,test:IdeRun){
 const a=runConfig(base)??{};
 const b=runConfig(test)??{};
 const rows:ConditionRow[]=[];
 const add=(key:string,label:string,baseText:string,testText:string,important=true,force=false)=>{
  if(force||baseText!==testText)rows.push({key,label,base:baseText,test:testText,important});
 };
 const protocolA=protocolOf(base,base.summary);
 const protocolB=protocolOf(test,test.summary);
 if(protocolA!=='unknown'&&protocolB!=='unknown')add('protocol','舵机协议 / 固件',protocolLabel(protocolA),protocolLabel(protocolB),true,protocolA!==protocolB);
 const lawA=controlLawOf(base,base.summary);
 const lawB=controlLawOf(test,test.summary);
 if(lawA&&lawB)add('controlLaw','飞控控制律',controlLawLabel(lawA),controlLawLabel(lawB),true,lawA!==lawB);
 const compA=compensationOf(base,base.summary);
 const compB=compensationOf(test,test.summary);
 if(compA!==null&&compB!==null)add('compensation','补偿回正开关',compA?'开启':'关闭',compB?'开启':'关闭',true,compA!==compB);
 if(compA===true&&compB===true){
  const fields=['cg_comp_gain','cg_comp_limit_deg','cg_comp_deadband_deg','cg_comp_leak_per_s','cg_comp_rate_limit_dps'] as const;
  if(hasAny(b, [...fields])||hasAny(a,[...fields]))add('compParams','补偿参数（增益/上限/死区/泄漏/限速）',fields.map(key=>numberText(a[key])).join(' / '),fields.map(key=>numberText(b[key])).join(' / '),true,fields.some(key=>stableValue(a[key])!==stableValue(b[key])));
 }
 for(const axis of ['x','y'] as const){
  const fields=[`kp_${axis}`,`ki_${axis}`,`kd_${axis}`];
  if(!hasAny(a,fields)&&!hasAny(b,fields))continue;
  const describe=(config:Record<string,unknown>)=>`P ${numberText(config[`kp_${axis}`])} · I ${numberText(config[`ki_${axis}`])} · D ${numberText(config[`kd_${axis}`])}`;
  add(`pid-${axis}`,`${axis.toUpperCase()} 轴 PID`,describe(a),describe(b),true,fields.some(key=>stableValue(a[key])!==stableValue(b[key])));
 }
 if(hasAny(a,['trim_x_deg','trim_y_deg'])||hasAny(b,['trim_x_deg','trim_y_deg'])){
  const describe=(config:Record<string,unknown>)=>`${numberText(config.trim_x_deg)}° / ${numberText(config.trim_y_deg)}°`;
  add('trim','X / Y 配平偏转',describe(a),describe(b),true,stableValue(a.trim_x_deg)!==stableValue(b.trim_x_deg)||stableValue(a.trim_y_deg)!==stableValue(b.trim_y_deg));
 }
 if(hasAny(a,['correction_limit_deg'])||hasAny(b,['correction_limit_deg']))add('limit','修正限幅',numberText(a.correction_limit_deg)+'°',numberText(b.correction_limit_deg)+'°',true,stableValue(a.correction_limit_deg)!==stableValue(b.correction_limit_deg));
 const target=(config:Record<string,unknown>)=>'X '+Number(config.target_x_deg??0)+'° / Y '+Number(config.target_y_deg??0)+'°';
 add('target','保持目标倾角',target(a),target(b),true,target(a)!==target(b));
 if(hasAny(a,['initial_x_deg','initial_y_deg'])||hasAny(b,['initial_x_deg','initial_y_deg'])){
  const describe=(config:Record<string,unknown>)=>`X ${numberText(config.initial_x_deg)}° / Y ${numberText(config.initial_y_deg)}°`;
  add('initial','初始机体倾角',describe(a),describe(b),true,stableValue(a.initial_x_deg)!==stableValue(b.initial_x_deg)||stableValue(a.initial_y_deg)!==stableValue(b.initial_y_deg));
 }
 if(hasAny(a,['duration_s'])||hasAny(b,['duration_s']))add('duration','计划实验时长',numberText(a.duration_s)+' s',numberText(b.duration_s)+' s',true,stableValue(a.duration_s)!==stableValue(b.duration_s));
 if(hasAny(a,['max_thrust_n','throttle_pct','max_rpm'])||hasAny(b,['max_thrust_n','throttle_pct','max_rpm'])){
  const describe=(config:Record<string,unknown>)=>`最大推力 ${numberText(config.max_thrust_n)} N · 基准油门 ${numberText(config.throttle_pct)}% · 最高转速 ${numberText(config.max_rpm,0)} RPM`;
  add('thrust','推力设置',describe(a),describe(b),true,['max_thrust_n','throttle_pct','max_rpm'].some(key=>stableValue(a[key])!==stableValue(b[key])));
 }
 if(hasAny(a,['mass_scale','cg_offset_mm'])||hasAny(b,['mass_scale','cg_offset_mm'])){
  const describe=(config:Record<string,unknown>)=>`质量比例 ${numberText(config.mass_scale)} · 重心偏移 ${numberText(config.cg_offset_mm)} mm`;
  add('mass','模型质量 / 重心',describe(a),describe(b),true,stableValue(a.mass_scale)!==stableValue(b.mass_scale)||stableValue(a.cg_offset_mm)!==stableValue(b.cg_offset_mm));
 }
 if(hasAny(a,['body_overrides','hardware_masses_g'])||hasAny(b,['body_overrides','hardware_masses_g'])){
  const changed=stableValue(a.body_overrides)!==stableValue(b.body_overrides)||stableValue(a.hardware_masses_g)!==stableValue(b.hardware_masses_g);
  if(changed)add('overrides','模型质量覆盖参数','A 记录配置','B 记录配置',true,true);
 }
 if(hasAny(a,['latency_ms','drop_pct'])||hasAny(b,['latency_ms','drop_pct'])){
  const describe=(config:Record<string,unknown>)=>`延迟 ${numberText(config.latency_ms)} ms · 丢帧 ${numberText(config.drop_pct)}%`;
  add('measurement','测量延迟 / 丢帧',describe(a),describe(b),true,stableValue(a.latency_ms)!==stableValue(b.latency_ms)||stableValue(a.drop_pct)!==stableValue(b.drop_pct));
 }
 if(hasAny(a,['use_truth'])||hasAny(b,['use_truth'])){
  const describe=(value:unknown)=>value===true?'真实姿态':value===false?'估计姿态':'—';
  add('attitude','姿态输入',describe(a.use_truth),describe(b.use_truth),true,a.use_truth!==b.use_truth);
 }
 if(hasAny(a,['neural_policy_id'])||hasAny(b,['neural_policy_id'])){
  const describe=(value:unknown)=>value?String(value):'未启用';
  add('policy','离线推理策略',describe(a.neural_policy_id),describe(b.neural_policy_id),true,stableValue(a.neural_policy_id)!==stableValue(b.neural_policy_id));
 }
 if(hasAny(a,['seed'])||hasAny(b,['seed']))add('seed','随机种子',numberText(a.seed,0),numberText(b.seed,0),false,stableValue(a.seed)!==stableValue(b.seed));
 if(base.summary.controller!==test.summary.controller)add('source','源码 / 编译快照',base.summary.controller.slice(0,10)+'…',test.summary.controller.slice(0,10)+'…',false,true);
 return rows;
}

function ConditionSummary({base,test}:{base:IdeRun;test:IdeRun}){
 const rows=buildRows(base,test);
 const configRows=rows.filter(row=>row.key!=='source');
 const important=configRows.filter(row=>row.important);
 const protocolDiff=configRows.some(row=>row.key==='protocol');
 const lawDiff=configRows.some(row=>row.key==='controlLaw');
 const onlyCompensation=configRows.length===1&&configRows[0].key==='compensation';
 const compUnknown=compensationOf(base,base.summary)===null||compensationOf(test,test.summary)===null;
 const protocolUnknown=protocolOf(base,base.summary)==='unknown'||protocolOf(test,test.summary)==='unknown';
 let lead='已记录的关键工况一致。';
 let tone:Tone='good';
 if(protocolDiff){
  lead='舵机协议或固件不同，执行器差异会混入响应，不能把曲线差异只归因于补偿回正。';
  tone='warn';
 }else if(lawDiff){
  lead='飞控控制律不同，响应差异不能只归因于补偿回正。';
  tone='warn';
 }else if(onlyCompensation){
  lead='控制工况仅补偿回正开关不同，可作为补偿效果对照；请同时核对下方记录状态与指标。';
  tone='good';
 }else if(important.length){
  lead=`存在 ${important.length} 项关键工况差异，曲线差异不能只归因于某一种算法。`;
  tone='warn';
 }else if(configRows.length){
  lead='关键控制工况一致，但随机种子存在差异，比较时留意噪声复现的影响。';
  tone='neutral';
 }else if(rows.some(row=>row.key==='source')){
  lead='实验配置相同，但源码或编译快照不同，比较时需留意代码版本变化。';
  tone='neutral';
 }
 const incomplete=base.summary.status!=='completed'||test.summary.status!=='completed';
 if(incomplete)tone='warn';
 const caveats=[
  incomplete?'存在未完成记录，实际时长可能不同，末态与稳定时间仅供参考。':null,
  compUnknown?'至少一条记录未注明补偿开关，无法判定是否为补偿对照。':null,
  protocolUnknown&&!protocolDiff?'至少一条记录未报告舵机总线，舵机协议无法完整核对。':null,
 ].filter((item):item is string=>!!item);
 if(caveats.length&&tone==='good')tone='neutral';
 return <section className={`rc-conditions ${tone}`} aria-label="工况差异提示">
  <div className="rc-condition-lead">{tone==='warn'?<CircleAlert size={15}/>:<span className="rc-condition-mark"/>}<strong>{lead}</strong></div>
  {caveats.map(item=><p className="rc-condition-note" key={item}>{item}</p>)}
  {rows.length>0&&<ul className="rc-condition-list">
   {rows.map(row=><li key={row.key}>
    <span>{row.label}</span>
    <div className="rc-condition-values"><b className="base">A</b>{row.base}<i>→</i><b className="test">B</b>{row.test}</div>
   </li>)}
  </ul>}
 </section>;
}

function MetricCards({base,test}:{base:IdeRun;test:IdeRun}){
 const bothCompleted=base.summary.status==='completed'&&test.summary.status==='completed';
 return <section className="rc-metrics" aria-label="关键指标变化">
  {metrics.map(metric=>{
   const a=base.summary[metric.key],b=test.summary[metric.key];
   const hasBoth=typeof a==='number'&&Number.isFinite(a)&&typeof b==='number'&&Number.isFinite(b);
   const delta=hasBoth?b-a:null;
   const unchanged=delta!==null&&Math.abs(delta)<Math.pow(10,-metric.digits);
   let tone:Tone='neutral';
   let deltaText='变化不可计算';
   if(delta!==null){
    deltaText=unchanged?'持平':`${delta<0?'下降':'升高'} ${Math.abs(delta).toFixed(metric.digits)}${metric.unit}`;
    if(bothCompleted&&!unchanged)tone=delta<0?'good':'warn';
   }
   return <div className="rc-metric" key={metric.key}>
    <span className="rc-metric-name">{metric.label}</span>
    <div className="rc-metric-values">
     <span><b className="base">A</b>{fixed(a,metric.digits)}<em>{metric.unit}</em></span>
     <i>→</i>
     <span><b className="test">B</b>{fixed(b,metric.digits)}<em>{metric.unit}</em></span>
    </div>
    <span className={`rc-metric-delta ${tone}`}>{deltaText}</span>
   </div>;
  })}
 </section>;
}

function RecordTag({kind,text}:{kind:'base'|'test'|'plain'|'on'|'off'|'unknown';text:string}){
 return <span className={`rc-badge ${kind}`}>{text}</span>;
}

function SlotMeta({run,summary}:{run?:IdeRun|null;summary:Summary}){
 const compensation=compensationOf(run,summary);
 const law=controlLawOf(run,summary);
 const protocol=protocolOf(run,summary);
 return <div className="rc-tags">
  <RecordTag kind={compensation===true?'on':compensation===false?'off':'unknown'} text={compensationLabel(compensation)}/>
  <RecordTag kind="plain" text={controlLawLabel(law)}/>
  <RecordTag kind="plain" text={protocolLabel(protocol)}/>
  <RecordTag kind="plain" text={statusText[summary.status]??summary.status}/>
 </div>;
}

export default function RecordCompare({runs}:{runs:Summary[]}){
 const [baseChoice,setBaseChoice]=useState('');
 const [testChoice,setTestChoice]=useState('');
 const [attemptA,setAttemptA]=useState(0);
 const [attemptB,setAttemptB]=useState(0);
 const baseSummary=runs.find(run=>run.id===baseChoice)??runs[0];
 const testSummary=runs.find(run=>run.id===testChoice&&run.id!==baseSummary?.id)??runs.find(run=>run.id!==baseSummary?.id);
 const baseId=baseSummary?.id??'';
 const testId=testSummary?.id??'';
 const loadedA=useRun(baseId,attemptA);
 const loadedB=useRun(testId,attemptB);
 if(runs.length<2||!baseSummary||!testSummary)return null;
 const swap=()=>{
  setBaseChoice(testId);
  setTestChoice(baseId);
 };
 const a=loadedA.run,b=loadedB.run;
 const ready=!!a&&!!b&&a.summary.id===baseId&&b.summary.id===testId;
 const loading=loadedA.loading||loadedB.loading;
 return <section id="record-comparison" className="record-compare panel" aria-label="两条记录对比">
  <div className="record-compare-head">
   <div><h2>测试记录对比</h2><p>选择基准 A 与对比 B，同图叠加倾角曲线并同步回放三维姿态。</p></div>
   <span className="record-compare-count">{runs.length} 条可选</span>
  </div>
  <div className="record-compare-pickers">
   <label className="rc-slot base">
    <span className="rc-slot-label"><b>A</b>基准记录</span>
    <select aria-label="基准记录 A" value={baseId} onChange={event=>{
     const next=event.target.value;
     if(next!==testId)setBaseChoice(next);
    }}>
     {runs.map(run=><option key={run.id} value={run.id} disabled={run.id===testId}>{optionLabel(run)}{run.id===testId?'（已在 B）':''}</option>)}
    </select>
    <SlotMeta run={a?.summary.id===baseId?a:null} summary={baseSummary}/>
   </label>
   <button type="button" className="rc-swap" onClick={swap} disabled={!baseId||!testId} aria-label="交换 A 与 B" title="交换基准与对比记录">
    <ArrowLeftRight size={15}/><span>交换</span>
   </button>
   <label className="rc-slot test">
    <span className="rc-slot-label"><b>B</b>对比记录</span>
    <select aria-label="对比记录 B" value={testId} onChange={event=>{
     const next=event.target.value;
     if(next!==baseId)setTestChoice(next);
    }}>
     {runs.map(run=><option key={run.id} value={run.id} disabled={run.id===baseId}>{optionLabel(run)}{run.id===baseId?'（已在 A）':''}</option>)}
    </select>
    <SlotMeta run={b?.summary.id===testId?b:null} summary={testSummary}/>
   </label>
  </div>
  {loadedA.error&&<div className="rc-load-error" role="alert"><span>A 记录：{loadedA.error}</span><button type="button" onClick={()=>setAttemptA(n=>n+1)}><RefreshCw size={13}/>重试</button></div>}
  {loadedB.error&&<div className="rc-load-error" role="alert"><span>B 记录：{loadedB.error}</span><button type="button" onClick={()=>setAttemptB(n=>n+1)}><RefreshCw size={13}/>重试</button></div>}
  {!ready&&!loadedA.error&&!loadedB.error&&loading&&<div className="rc-loading" role="status"><LoaderCircle size={15} className="spin"/><span>正在读取 A / B 的曲线、配置与回放数据…</span></div>}
  {ready&&<>
   <ConditionSummary base={a} test={b}/>
   <MetricCards base={a} test={b}/>
   <p className="rc-metric-note">指标变化按 B − A 计算；倾角、稳定时间与输出受限占比越低通常表示响应越平稳。任一记录未正常完成时，变化不着色。</p>
   <div className="record-compare-output">
    <IdeCompare key={baseId+':'+testId} base={a} test={b} baseLabel="基准 A" testLabel="对比 B"/>
   </div>
  </>}
 </section>;
}
