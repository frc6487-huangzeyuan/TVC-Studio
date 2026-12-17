import {memo,useEffect,useMemo,useRef,useState} from 'react';
import {Download,FolderOpen,Save,Upload} from 'lucide-react';
import type {Summary as Run} from './types';
import type {RecordInfo} from './episodeSources';
import {archive,download,quality,readDataset,seriesKey,storeTrials,summarize,unpack} from './labData';
import type {Dataset,Details,Loaded,Series,Summary,Trial} from './labData';
import {compareSeries} from './labStats';
import {seriesCsv} from './labCsv';
import LabChart from './LabChart';
import ValidityMap from './ValidityMap';
import Sim2RealThreePoint from './Sim2RealThreePoint';
import './research.css';

const defaults:Details={standard:'',deviceDelay:0,bound:null,study:'',model:'',device:'',trial:'',x:'',y:'',purpose:'验证',dataKind:'unclassified',notes:'',delay:0,tolerance:50,threshold:0};
const fmt=(v:number|null)=>v==null?'—':String(Number(v.toPrecision(5)));
const percent=(v:number|null)=>v==null?'—':(v*100).toFixed(1)+'%';
const message=(e:unknown)=>e instanceof Error?e.message:String(e);
function dataset({source,name,raw}:Dataset){return {source,name,raw};}

function Source({title,data,options,select,series,disabled}:{
 title:string;data?:Loaded;options:{value:string;label:string}[];select:(key:string,file?:File)=>void;series?:Series;disabled:boolean;
}){
 const stats=useMemo(()=>series&&quality(series.points),[series]);
 return <section className="lab-source">
  <h3>{title}</h3>
  <div className="lab-line">
   <select aria-label={title} disabled={disabled} value={data?.source??''} onChange={e=>select(e.target.value)}>
    <option value="">选择记录</option>
    {data&&!options.some(o=>o.value===data.source)&&<option value={data.source}>{data.name}</option>}
    {options.map(o=><option key={o.value} value={o.value}>{o.label}</option>)}
   </select>
   <label className="button secondary" title="导入 CSV、JSON、JSONL"><FolderOpen size={15}/>导入
    <input hidden type="file" aria-label={'导入'+title} disabled={disabled} accept=".csv,.json,.jsonl,.ndjson" onChange={e=>{
     const file=e.target.files?.[0];e.target.value='';if(file)select('file',file);
    }}/>
   </label>
   {series&&<button className="icon-button" title={'导出'+title+' CSV'} onClick={()=>download(title+'.csv',seriesCsv(series.name,series.unit,series.points))}><Download size={16}/></button>}
  </div>
  {series&&stats&&<small title="间断指相邻时间差超过中位间隔的 3 倍">{series.points.length} 帧 · {fmt(stats.duration)} s · 缺失 {stats.missing} · 间断 {stats.gaps} · 无效行 {data?.invalid}
   {stats.median!=null&&' · 中位间隔 '+fmt(stats.median*1000)+' ms'}</small>}
  {stats&&stats.events.length>0&&<details className="lab-quality">
   <summary>质量明细 · {stats.events.length} 处</summary>
   <small>间断按相邻时间差超过中位间隔的 3 倍标记。</small>
   {stats.events.map((event,i)=><div key={i}>{fmt(event.time)} s　{event.issue}</div>)}
  </details>}
 </section>;
}

function ResearchLab({runs}:{runs:Run[]}){
 const [tab,setTab]=useState('数据对照');
 const [records,setRecords]=useState<Summary[]>([]);
 const [devices,setDevices]=useState<RecordInfo[]>([]);
 const [prediction,setPrediction]=useState<Loaded>();
 const [reference,setReference]=useState<Loaded>();
 const [external,setExternal]=useState<Loaded>();
 const [triple,setTriple]=useState(false);
 const [selected,setSelected]=useState('');
 const [form,update]=useState(defaults);
 const [status,setStatus]=useState('');
 const [error,setError]=useState('');
 const [busy,setBusy]=useState(true);
 const writing=useRef(false);
 const [query,setQuery]=useState('');
 const [range,setRange]=useState<[string,string]>(['','']);
 useEffect(()=>{
  let cancelled=false;
  async function init(){
   const rows:Trial[]=await archive(store=>store.getAll());
   const summaries:Summary[]=[];
   for(const row of rows){
    if(cancelled)return;
    try{summaries.push((await unpack(row)).summary);}
    catch(e){if(!cancelled)setError('实验包读取失败 · '+message(e));}
   }
   if(!cancelled)setRecords(summaries.sort((a,b)=>b.created.localeCompare(a.created)));
  }
  setBusy(true);
  init().catch(e=>setError(message(e))).finally(()=>{if(!cancelled)setBusy(false);});
  fetch('/api/real/records').then(r=>r.json()).then(list=>{if(!cancelled&&Array.isArray(list))setDevices(list);}).catch(()=>setError('设备记录读取失败。'));
  return ()=>{cancelled=true;};
 },[]);
 async function task(action:()=>Promise<void>){
  if(writing.current||busy)return;
  writing.current=true;
  setBusy(true);setError('');setStatus('');
  try{await action();}catch(e){setError(message(e));}finally{writing.current=false;setBusy(false);}
 }
 function choose(side:'prediction'|'reference'|'external',key:string,file?:File){
  void task(async()=>{
   if(side==='prediction')setPrediction(undefined);
   else if(side==='external')setExternal(undefined);
   else setReference(undefined);
   const data=key?await readDataset(key,file):undefined;
   if(side==='prediction'){
    setPrediction(data);
    const model=data?.model??runs.find(r=>'sim:'+r.id===key)?.controller;
    update(old=>({...old,model:model||''}));
   }else if(side==='external')setExternal(data);
   else setReference(data);
   setRange(['','']);
  });
 }
 const sources=[prediction,reference,external].filter((s):s is Loaded=>!!s);
 const common=sources[0]?.series.filter(item=>sources.every(s=>s.series.some(other=>seriesKey(item)===seriesKey(other))))??[];
 const channel=common.find(s=>seriesKey(s)===selected)??common[0];
 const a=prediction?.series.find(s=>channel&&seriesKey(s)===seriesKey(channel));
 const b=reference?.series.find(s=>channel&&seriesKey(s)===seriesKey(channel));
 const c=external?.series.find(s=>channel&&seriesKey(s)===seriesKey(channel));
 const valid=Number.isFinite(form.delay)&&Number.isFinite(form.tolerance)&&form.tolerance>=0&&
  (form.bound===null||(Number.isFinite(form.bound)&&form.bound>=0))&&Number.isFinite(form.deviceDelay);
 const result=useMemo(()=>a&&b&&valid&&(!triple||c)?
  compareSeries(a.points,(c??b).points,form.delay,form.tolerance,c?b.points:undefined,form.deviceDelay,form.bound??0):null,
  [a,b,c,triple,valid,form.delay,form.tolerance,form.deviceDelay,form.bound]);
 const pairs=useMemo(()=>result?.pairs.filter(p=>(!range[0]||p.time>=Number(range[0]))&&(!range[1]||p.time<=Number(range[1])))??[],[result,range]);
 function show(trial:Trial,left:Loaded,right:Loaded,third?:Loaded){
  const {prediction,reference,external,format,id,created,channel,unit,...details}=trial;
  setExternal(third);setTriple(!!third);
  setPrediction(left);setReference(right);update(details);
  setSelected(JSON.stringify([channel,unit]));setRange(['','']);setTab('数据对照');
 }
 function open(id:string){
  void task(async()=>{
   const trial:Trial=await archive(store=>store.get(id));
   const data=await unpack(trial);
   show(data.trial,data.a,data.b,data.c);
   setStatus('已载入 '+trial.trial+' · 另存请更换重复编号');
  });
 }
 function unique(trial:Trial,existing:Summary[]){
  if(existing.some(r=>r.id===trial.id))throw new Error('此实验已归档。');
  if(existing.some(r=>r.study===trial.study&&r.trial===trial.trial&&r.channel===trial.channel&&r.model===trial.model))throw new Error('同一研究、模型和通道下的重复编号已存在。');
 }
 async function save(trial:Trial,left:Loaded,right:Loaded,third?:Loaded){
  unique(trial,records);
  const summary=summarize(trial,left,right,third);
  await storeTrials([trial]);
  setRecords(old=>[summary,...old].sort((a,b)=>b.created.localeCompare(a.created)));
  setStatus('已归档 · '+trial.trial);
 }
 async function importCollection(trials:Trial[]){
  if(!Array.isArray(trials)||!trials.length)throw new Error('实验集合为空。');
  const all=[...records];
  const incoming:Trial[]=[];
  for(const trial of trials){
   const {summary}=await unpack(trial);
   if(records.some(r=>r.id===trial.id))continue;
   unique(trial,all);
   all.push(summary);incoming.push(trial);
  }
  if(incoming.length)await storeTrials(incoming);
  setRecords(all.sort((a,b)=>b.created.localeCompare(a.created)));
  setStatus('已导入 '+incoming.length+' 条 · 跳过已有记录 '+(trials.length-incoming.length)+' 条');
  setTab('实验档案');
 }
 function add(){
  void task(async()=>{
   if(!prediction||!reference||!channel||!result?.pairs.length)throw new Error('请先载入可配对的数据。');
   if(![form.study,form.model,form.device,form.trial,form.x,form.y].every(s=>s.trim())||!(form.threshold>0))throw new Error('请填写实验信息和正数误差阈值。');
   if(triple&&(!external||!form.standard.trim()))throw new Error('请填写外部参考仪器及版本。');
   const trial:Trial={...form,standard:form.standard.trim(),study:form.study.trim(),trial:form.trial.trim(),x:form.x.trim(),y:form.y.trim(),
    id:crypto.randomUUID(),format:'studio.study.v2',external:external?dataset(external):undefined,created:new Date().toISOString(),channel:channel.name,unit:channel.unit,
    prediction:dataset(prediction),reference:dataset(reference)};
   await save(trial,prediction,reference,external);
  });
 }
 function number(key:'threshold'|'delay'|'tolerance'|'deviceDelay',label:string){
  return <label>{label}<input type="number" step="any" min={key==='delay'||key==='deviceDelay'?undefined:0}
   value={Number.isFinite(form[key])&&(key!=='threshold'||form[key]!==0)?form[key]:''}
   onChange={e=>update({...form,[key]:e.target.valueAsNumber})}/></label>;
 }
 const matched=records.filter(r=>[r.study,r.trial,r.device,r.standard,r.model,r.channel,r.x,r.y,r.notes].join(' ').toLowerCase().includes(query.trim().toLowerCase()));
 return <div className="research">
  <div className="page-heading"><h1>科研实验</h1>
   <label className="button secondary"><Upload size={15}/>导入实验包
    <input type="file" hidden accept=".json" aria-label="导入实验包" disabled={busy} onChange={e=>{
     const file=e.target.files?.[0];e.target.value='';
     if(file)void task(async()=>{
      const input=JSON.parse(await file.text());
      if(input?.format==='studio.collection.v1'){
       await importCollection(input.trials);
      }else{
       const {a,b,c,trial}=await unpack(input);
       await save(trial,a,b,c);show(trial,a,b,c);
      }
     });
    }}/>
   </label>
  </div>
  <div className="lab-tabs">{['数据对照','Sim2Real 三点','实验档案','可信范围'].map(name=><button key={name} aria-pressed={tab===name}
   onClick={()=>{setTab(name);setError('');setStatus('');}}>{name}{name==='实验档案'?' · '+records.length:''}</button>)}</div>
  {error&&<p className="tuning-inline-error" role="alert">{error}</p>}
  {(busy||status)&&<p role="status">{busy?'正在读取或保存…':status}</p>}
  {tab==='数据对照'&&<>
   <section className="panel lab-block">
    <div className="lab-line">
     <h2>{triple?'三路测量对照':'双路数据对照'}</h2>
     <button className="button secondary" disabled={busy} aria-pressed={triple} onClick={()=>{
      setTriple(!triple);setExternal(undefined);
      update({...form,standard:'',deviceDelay:0,bound:null});
     }}>{triple?'移除外部参考':'添加外部参考'}</button>
    </div>
    <div className={'lab-grid'+(triple?' lab-triple':'')}>
     <Source title="模型预测" disabled={busy} data={prediction} series={a} select={(key,file)=>choose('prediction',key,file)}
      options={runs.map(r=>({value:'sim:'+r.id,label:r.created_at+' · '+r.controller.slice(0,7)+' · '+r.status}))}/>
     <Source title={triple?'设备观测':'实测参考'} disabled={busy} data={reference} series={b} select={(key,file)=>choose('reference',key,file)}
      options={devices.filter(r=>r.count&&r.status!=='recording').map(r=>({value:'dev:'+r.id,label:r.id+' · '+r.count+' 帧'}))}/>
     {triple&&<Source title="外部参考" disabled={busy} data={external} series={c} select={(key,file)=>choose('external',key,file)} options={[]}/>}
    </div>
    {(!prediction||!reference||(triple&&!external))&&<p>支持工作台 JSON、设备 JSONL 和 CSV。CSV 首列为 time（秒）或 time_ms，数据列如 位移[mm]，可附 位移_low[mm] 和 位移_high[mm]。</p>}
    {sources.length>1&&!channel&&<p role="alert">没有名称和单位一致的观测量。</p>}
    <div className="lab-grid lab-controls">
     <label>观测量<select disabled={!channel} value={channel?seriesKey(channel):''} onChange={e=>{setSelected(e.target.value);update({...form,bound:null,threshold:0});}}>
      {!channel&&<option value="">等待数据</option>}
      {common.map(s=><option key={seriesKey(s)} value={seriesKey(s)}>{s.name} · {s.unit}</option>)}
     </select></label>
     {number('delay','预测延后 (ms)')}{number('tolerance','配对容差 (ms)')}
     {triple&&<label>外部参考仪器 / 版本<input value={form.standard} onChange={e=>update({...form,standard:e.target.value})}/></label>}
     {triple&&number('deviceDelay','设备延后 (ms)')}
     <label>参考绝对误差上限 ±{channel?' ('+channel.unit+')':''}
      <input type="number" min="0" step="any" placeholder="未声明" value={form.bound??''}
       onChange={e=>update({...form,bound:e.target.value===''?null:e.target.valueAsNumber})}/>
     </label>
    </div>
   </section>
   {!valid&&<p role="alert">请填写时间偏移以及非负的配对容差和误差上限。</p>}
   {result&&channel&&<section className="panel lab-block">
    <div className="lab-line"><h2>一致性分析 · {channel.unit}</h2>
     <button className="button secondary" disabled={!result.pairs.length} onClick={()=>download('residuals.csv',
      [triple?'time,predicted,observed,residual,low,high,device,device_residual':'time,predicted,observed,residual,low,high',...result.pairs.map(p=>[p.time,p.predicted,p.observed,p.residual,p.low,p.high,...(triple?[p.device,p.deviceResidual]:[])].join(','))].join('\n'))}>导出配对 CSV</button>
    </div>
    <div className="lab-metrics">{[['RMSE',fmt(result.rmse)],['MAE',fmt(result.mae)],['偏差',fmt(result.bias)],['最大绝对差',fmt(result.peak)],['配对覆盖率',percent(result.coverage)],['预测区间覆盖率',percent(result.intervalCoverage)]].map(([k,v])=><div key={k}><small>{k}</small><strong>{v}</strong></div>)}</div>
    {triple&&<div className="lab-metrics lab-three-values">
     <div><small>模型 − 外部参考 RMSE</small><strong>{fmt(result.rmse)}</strong></div>
     <div><small>设备 − 外部参考 RMSE</small><strong>{fmt(result.deviceRmse)}</strong></div>
     <div><small>模型 − 设备 RMSE</small><strong>{fmt(result.modelDeviceRmse)}</strong></div>
    </div>}
    {form.bound!==null&&result.rmse!==null&&<div className="lab-bound">
     <strong>参考误差下的模型 RMSE 范围　[{fmt(result.lower)}, {fmt(result.upper)}] {channel.unit}</strong>
     <p>假设每个参考值的绝对误差 ≤ {form.bound} {channel.unit}。仅反映测量误差，不含时间偏移或重复实验差异。</p>
    </div>}
    <p>全段配对 {result.pairs.length} / {(c??b)?.points.length} 帧 · 含预测区间 {result.intervalCount} 帧 · 残差 = 预测 − {triple?'外部参考 · 仅计三路共同匹配帧':'参考'}</p>
    {result.pairs.length?<><div className="lab-line">
     {['图表起点 (s)','图表终点 (s)'].map((label,i)=><label key={label}>{label}<input type="number" step="any" value={range[i]} onChange={e=>setRange(i?[range[0],e.target.value]:[e.target.value,range[1]])}/></label>)}
     <button className="text-button" onClick={()=>setRange(['',''])}>显示全段</button>
    </div>
    {pairs.length?<LabChart pairs={pairs} unit={channel.unit}/>:<p>所选时间段没有样本。</p>}</>:<p>没有有效配对，请检查时间范围、单位和容差。</p>}
   </section>}
   <form className="panel lab-block" onSubmit={e=>{e.preventDefault();add();}}>
    <div className="lab-line"><h2>实验信息</h2><button className="button primary" disabled={busy||!result?.pairs.length}><Save size={15}/>归档实验</button></div>
    <div className="lab-grid lab-fields">
     {([['study','研究名称'],['model','模型版本'],['device',triple?'观测设备 / 版本':'参考设备 / 版本'],['trial','重复编号'],['x','条件 X'],['y','条件 Y']] as const).map(([key,label])=>
      <label key={key}>{label}<input required value={form[key]} onChange={e=>update({...form,[key]:e.target.value})}/></label>)}
     <label>数据用途<select aria-label="数据用途" value={form.purpose} onChange={e=>update({...form,purpose:e.target.value as Details['purpose']})}>{['校准','验证','测试'].map(n=><option key={n}>{n}</option>)}</select></label>
     <label>数据属性<select aria-label="数据属性" value={form.dataKind??'unclassified'} onChange={e=>update({...form,dataKind:e.target.value as Details['dataKind']})}>
      <option value="unclassified">未声明</option><option value="measured">实测</option><option value="synthetic">合成</option>
     </select></label>
     {number('threshold','RMSE 阈值'+(channel?' ('+channel.unit+')':''))}
    </div>
    <label>实验日志<textarea value={form.notes} onChange={e=>update({...form,notes:e.target.value})}/></label>
   </form>
  </>}
  {tab==='实验档案'&&<section className="panel lab-block">
   <div className="lab-line"><h2>实验档案</h2><input type="search" placeholder="搜索实验或日志" value={query} onChange={e=>setQuery(e.target.value)}/></div>
   <div className="lab-line">
    <span>匹配 {matched.length} 条</span>
    <button className="button secondary" disabled={busy||!matched.length} onClick={()=>task(async()=>{
     const ids=new Set(matched.map(row=>row.id));
     const all:Trial[]=await archive(store=>store.getAll());
     download('studies.json',JSON.stringify({format:'studio.collection.v1',trials:all.filter(row=>ids.has(row.id))}));
    })}>导出筛选结果</button>
   </div>
   <p>归档保存在当前浏览器。实验包包含各路原始输入、实验信息及配对设置，可导入后重新计算。</p>
   {!matched.length&&<p>{query?'没有匹配记录':'暂无归档实验'}</p>}
   {matched.map(r=><div className="lab-row" key={r.id}>
    <div><strong>{r.study} · {r.trial}</strong><small>{new Date(r.created).toLocaleString()} · {r.purpose} · {r.standard?'三路':'双路'} · {r.x} / {r.y}</small></div>
    <div>{r.channel} · RMSE {fmt(r.rmse)} {r.unit}<small>{r.count} 对 · {percent(r.coverage)}</small></div>
    <button className="button secondary" onClick={()=>open(r.id)}>打开</button>
    <button className="button secondary" onClick={()=>task(async()=>{
     const data=await archive(store=>store.get(r.id));
     download('study-'+r.id+'.json',JSON.stringify(data));
    })}>导出实验包</button>
   </div>)}
  </section>}
  {tab==='Sim2Real 三点'&&<Sim2RealThreePoint records={records.length} openTrial={open}/>}
  {tab==='可信范围'&&(records.length?<ValidityMap records={records} open={open}/>:<section className="panel lab-block"><h2>暂无验证证据</h2><p>归档独立实验后，按条件 X、Y 查看各组合的误差区间。</p></section>)}
 </div>;
}

export default memo(ResearchLab);
