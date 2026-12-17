import {useEffect,useMemo,useRef,useState} from 'react';
import {CartesianGrid,Line,LineChart,ReferenceLine,ResponsiveContainer,Tooltip,XAxis,YAxis} from 'recharts';
import {ChevronLeft,ChevronRight,Download,ExternalLink,FolderOpen,Pause,Play,RefreshCw} from 'lucide-react';
import {channels,nearest,pairTrace,traceChannel} from './deviceTrace';
import type {Episode,Reading,Sample,Signal} from './deviceTrace';
import {deviceFrame,type DeviceModelBody} from './devicePose';
import type {Summary} from './types';
import Scene from './Scene';

import {adapters,loadEpisode,type RecordInfo} from './episodeSources';
import './ide.css';
type Props={runs:Summary[];initial:{id:string};visible:boolean;api:(path:string)=>Promise<any>;inspect?:(id:string)=>void};
type Source={id:string;data?:Episode;error?:string;buildId?:string};
const empty:Sample[]=[];
const format=(v?:number|null)=>v==null?'—':v.toFixed(2);

function useSource(){
 const [source,set]=useState<Source>({id:''});
 const task=useRef<AbortController|null>(null);
 useEffect(()=>()=>task.current?.abort(),[]);
 async function load(id:string,file?:File){
  task.current?.abort();
  const controller=new AbortController();
  task.current=controller;
  const signal=controller.signal;
  set({id});
  if(!id||id==='live')return;
  try{
   const {data,buildId}=await loadEpisode(id,signal,file);
   if(!signal.aborted)set({id,data,buildId});
  }catch(e){
   if(!signal.aborted)set({id,error:e instanceof SyntaxError?'文件格式错误，请选择有效的 JSON 或 JSONL。':String(e instanceof Error?e.message:e)});
  }
 }
 return {source,load};
}

function useLive(enabled:boolean){
 const [data,setData]=useState<Episode>();
 const [online,setOnline]=useState(false);
 useEffect(()=>{
  if(!enabled||!window.BroadcastChannel)return;
  const channel=new BroadcastChannel(traceChannel);
  let start=0,previous=-1,reference='',version='',last=0,dirty=false;
  let rows:Sample[]=[];
  let label='';
  channel.onmessage=event=>{
   const value:Reading|null=event.data;
   if(!value){last=0;setOnline(false);return;}
   const {point,firmware}=value;
   if(!point||!Number.isFinite(point.time))return;
   if(last&&reference===value.reference&&version===firmware&&point.time===previous)return;
   if(!last||reference!==value.reference||version!==firmware||point.time<previous){
    rows=[];start=point.time;reference=value.reference;
   }
   previous=point.time;version=firmware;last=performance.now();
   rows.push({...point,time:point.time-start});
   if(rows.length>3000)rows=rows.slice(-3000);
   label='设备 · '+firmware;
   dirty=true;
  };
  const timer=setInterval(()=>{
   if(last&&performance.now()-last>2500)last=0;
   setOnline(!!last);
   if(dirty){setData({label,rows:[...rows],invalid:0});dirty=false;}
  },150);
  return ()=>{channel.close();clearInterval(timer);setOnline(false);setData(undefined);};
 },[enabled]);
 return {data,online};
}

function exportEpisode(data:Episode){
 const blob=new Blob([JSON.stringify({format:'studio.episode.v1',channels,...data})],{type:'application/json'});
 const link=document.createElement('a');
 link.download='studio-'+Date.now()+'.json';
 link.href=URL.createObjectURL(blob);
 link.click();
 setTimeout(()=>URL.revokeObjectURL(link.href),2000);
}

function modelFrame(sample:Sample|undefined,model:DeviceModelBody[]|null){
 if(sample?.pose?.length)return {pose:sample.pose,thrust:0};
 if(sample?.angles&&model)return deviceFrame(model,sample.angles,null);
}

export default function IdeReplay({runs,initial,visible,api,inspect}:Props){
 const a=useSource(),b=useSource();
 const [records,setRecords]=useState<RecordInfo[]>([]);
 const [model,setModel]=useState<DeviceModelBody[]|null>(null);
 const [error,setError]=useState('');
 const [refresh,setRefresh]=useState(0);
 const [signal,setSignal]=useState<Signal>('tilt');
 const [delay,setDelay]=useState('0');
 const [cursor,setCursor]=useState(0);
 const [speed,setSpeed]=useState(1);
 const [playing,setPlaying]=useState(false);
 const [freeze,setFreeze]=useState<Episode>();
 const isLive=a.source.id==='live';
 const live=useLive(isLive&&visible);
 const primary=isLive?freeze??live.data:a.source.data;
 const secondary=b.source.data;
 const rows=primary?.rows??empty,other=secondary?.rows??empty;
 const follow=isLive&&!freeze&&live.online;
 const offset=Number(delay)/1000;
 const paired=useMemo(()=>pairTrace(rows,other,offset,signal),[rows,other,offset,signal]);
 useEffect(()=>{if(follow)setCursor(rows.length-1);},[follow,rows.length]);
 const index=follow?rows.length-1:Math.min(cursor,rows.length-1);
 const point=rows[index];
 const match=point?nearest(other,point.time-offset):undefined;
 const unit=channels[signal].unit;
 const left=modelFrame(point,model),right=modelFrame(match,model);
 const opened=useRef<Props['initial']|null>(null);
 useEffect(()=>()=>{opened.current=null;},[]);
 useEffect(()=>{
  if(!visible||opened.current===initial)return;
  opened.current=initial;
  const id=initial.id||(runs.length?'sim:'+runs[0].id:'');
  if(id)select('A',id);

 },[initial,visible]);
 useEffect(()=>{
  if(!visible){setPlaying(false);return;}
  let disposed=false;
  setError('');
  api('/real/records').then(items=>{if(!disposed)setRecords(items);}).catch(e=>{if(!disposed)setError(e.message);});
  api('/real/model').then(value=>{if(!disposed)setModel(value);}).catch(e=>{if(!disposed)setError(e.message);});
  return ()=>{disposed=true;};
 },[visible,refresh]);
 useEffect(()=>{
  if(!playing||rows.length<2||follow)return;
  const origin=performance.now(),start=index===rows.length-1?0:index;
  let current=start;
  const timer=setInterval(()=>{
   const time=rows[start].time+(performance.now()-origin)*speed/1000;
   while(current+1<rows.length&&rows[current+1].time<=time)current++;
   setCursor(current);
   if(current===rows.length-1)setPlaying(false);
  },30);
  return ()=>clearInterval(timer);
 },[playing,speed,rows,follow]);
 function select(side:'A'|'B',id:string,file?:File){
  setPlaying(false);setDelay('0');
  if(side==='A'){setCursor(0);setFreeze(undefined);}
  void (side==='A'?a:b).load(id,file);
 }
 function picker(side:'A'|'B',source:Source,data?:Episode){
  return <div className="trace-source">
   <div>
    <strong>{side}</strong>
    <select aria-label={'数据源 '+side} value={source.id} onChange={e=>select(side,e.target.value)}>
     <option value="">{side==='A'?'选择记录':'添加对照记录'}</option>
     {side==='A'&&<option value="live">实时 · {inspect?'设备窗口':'当前设备'}</option>}
     {source.id==='file'&&<option value="file">{data?.label||'本地文件'}</option>}
     {Object.entries(adapters).map(([key,adapter])=><optgroup key={key} label={adapter.title}>
      {adapter.options(runs,records).map(item=><option key={item.id} value={key+':'+item.id} disabled={item.disabled}>{item.label}</option>)}
     </optgroup>)}
    </select>
    <label title="导入 JSON / JSONL"><FolderOpen size={16}/><input type="file" aria-label={'导入 '+side} accept=".json,.jsonl,.ndjson" onChange={e=>{
     const file=e.target.files?.[0];e.target.value='';if(file)select(side,'file',file);
    }}/></label>
    {data&&<button title={'导出 '+side} onClick={()=>exportEpisode(data)}><Download size={15}/></button>}
   </div>
   {source.error?<p role="alert">{source.error}<button onClick={()=>select(side,'')}>清除</button></p>:
    data?<small title={data.label}>{data.label} · {data.rows.length} 帧{data.invalid?' · 跳过 '+data.invalid+' 行':''}</small>:
    source.id&&source.id!=='live'?<small>读取中…</small>:null}
  </div>;
 }
 if(!visible)return null;
 return <div className="trace">
  <div className="ide-section">
   <strong>同步回放</strong>
   <button title="刷新实测记录" onClick={()=>setRefresh(v=>v+1)}><RefreshCw size={14}/></button>
   {inspect&&<button onClick={()=>{
    const url=new URL(location.href);url.hash='real';
    if(!window.open(url,'studio-device'))setError('请允许弹窗或在同一浏览器另开真实飞控页。');
   }}>设备窗口<ExternalLink size={13}/></button>}
  </div>
  {error&&<p role="alert">{error}</p>}
  {picker('A',a.source,primary)}
  {isLive&&<div className="ide-section">
   <span>{live.online?'设备在线':'设备离线'}{freeze?' · 已冻结':!live.online&&primary?' · 历史缓存':''}</span>
   <button disabled={!primary} onClick={()=>{setPlaying(false);setCursor(0);setFreeze(freeze?undefined:primary);}}>{freeze?'返回实时':'冻结回放'}</button>
  </div>}
  {picker('B',b.source,secondary)}
  {!point?<p>{isLive?(inspect?'在同一浏览器的设备窗口连接飞控，等待遥测。':'等待当前设备遥测。'):'选择仿真或实测记录，也可从文件夹图标导入 JSON、JSONL。'}</p>:<>
   <div className="ide-section">
    <select aria-label="观测量" value={signal} onChange={e=>setSignal(e.target.value as Signal)}>
     {Object.entries(channels).map(([id,c])=><option key={id} value={id}>{c.name} · {c.unit}</option>)}
    </select>
    {secondary&&<label>B 延后 <input type="number" aria-label="B 延后毫秒" step="10" value={delay} onChange={e=>setDelay(e.target.value)}/> ms</label>}
   </div>
   <div className="trace-values">
    <b>A　{format(point[signal])} {unit}</b>
    {secondary&&<b>B　{format(match?.[signal])} {unit}</b>}
   </div>
   <ResponsiveContainer width="100%" height={158}>
    <LineChart data={paired.chart} margin={{top:10,right:12,bottom:0,left:-18}}>
     <CartesianGrid vertical={false} stroke="var(--line)"/>
     <XAxis type="number" dataKey="time" domain={['dataMin','dataMax']} fontSize={10} tickFormatter={n=>n.toFixed(2)+'s'}/>
     <YAxis fontSize={10}/><Tooltip formatter={v=>Number(v).toFixed(3)+' '+unit} labelFormatter={t=>Number(t).toFixed(3)+' s'}/>
     <Line name="A" dataKey="a" stroke="var(--accent)" strokeWidth={2} dot={rows.length===1} isAnimationActive={false}/>
     {secondary&&<Line name="B" dataKey="b" stroke="var(--teal)" strokeWidth={2} strokeDasharray="5 3" dot={false} isAnimationActive={false}/>}
     <ReferenceLine x={point.time} stroke="var(--muted)"/>
    </LineChart>
   </ResponsiveContainer>
   {!follow&&<div className="trace-player">
    <button aria-label="上一帧" disabled={index===0} onClick={()=>{setPlaying(false);setCursor(index-1);}}><ChevronLeft size={15}/></button>
    <button aria-label={playing?'暂停回放':'播放记录'} disabled={rows.length<2} onClick={()=>setPlaying(!playing)}>{playing?<Pause size={15}/>:<Play size={15}/>}</button>
    <button aria-label="下一帧" disabled={index===rows.length-1} onClick={()=>{setPlaying(false);setCursor(index+1);}}><ChevronRight size={15}/></button>
    <input aria-label="回放帧" type="range" min={0} max={rows.length-1} value={index} onChange={e=>{setPlaying(false);setCursor(e.target.valueAsNumber);}}/>
    <select aria-label="回放速度" value={speed} onChange={e=>setSpeed(Number(e.target.value))}>{[.25,.5,1,2,4].map(n=><option key={n} value={n}>{n}×</option>)}</select>
   </div>}
   <div className="trace-meta"><span>{point.time.toFixed(3)} s · {index+1}/{rows.length}</span>
    {inspect&&a.source.buildId&&<button onClick={()=>inspect(a.source.buildId!)}>对比 A 源码</button>}
   </div>
   {secondary&&<p title="以 A 为时间轴，匹配前后 50 ms 内最近的 B 帧，仅统计有效重叠样本。">
    {paired.count?paired.count+' 对 · 均方根差 '+format(paired.rms)+unit+' · 最大差 '+format(paired.peak)+unit:'没有可配对的有效帧'}
   </p>}
   {(left||right)&&<div className="ide-replay">
    {([left,right] as const).map((frame,i)=>frame?<div key={i}>
     <small>{i?'B':'A'} · {(i?match:point)?.angles?'估计姿态 · 云台参考位':'仿真姿态'}</small>
     <Scene frame={frame}/>
    </div>:null)}
   </div>}
   {point[signal]==null&&<p>当前帧缺少有效的{channels[signal].name}。</p>}
  </>}
 </div>;
}
