import {useEffect,useMemo,useState} from 'react';
import {LineChart,ResponsiveContainer,Line,ReferenceLine,Tooltip,XAxis,YAxis,CartesianGrid} from 'recharts';
import type {Build,Frame,Summary,Config} from './types';
import Scene from './Scene';

export type IdeRun={summary:Summary;telemetry:Frame[];run:{build:Build;config:Config}};

function readable(value:unknown){
 if(typeof value==='number')return String(Number(value.toFixed(4)));
 if(value==null)return '—';
 return typeof value==='object'?JSON.stringify(value):String(value);
}

export default function IdeCompare({base,test,baseLabel='基准',testLabel='本次'}:{base:IdeRun;test:IdeRun;baseLabel?:string;testLabel?:string}){
 const [index,setIndex]=useState(0),[playing,setPlaying]=useState(false);
 const data=useMemo(()=>{
  const rows=new Map<number,{time:number;base?:number;test?:number}>();
  for(const key of ['base','test'] as const){
   for(const frame of (key==='base'?base:test).telemetry){
    const row=rows.get(frame.time)??{time:frame.time};
    row[key]=frame.tilt??Math.hypot(frame.x,frame.y);
    rows.set(frame.time,row);
   }
  }
  return Array.from(rows.values()).sort((a,b)=>a.time-b.time);
 },[base,test]);
 const time=data[index]?.time??0;
 const changed=(Object.keys(test.run.config) as (keyof Config)[]).filter(key=>
  JSON.stringify(test.run.config[key])!==JSON.stringify(base.run.config[key]));
 useEffect(()=>{
  if(!playing)return;
  const timer=setInterval(()=>setIndex(i=>Math.min(i+1,data.length-1)),20);
  return ()=>clearInterval(timer);
 },[playing,data]);
 useEffect(()=>{if(index>=data.length-1)setPlaying(false);},[index,data]);
 const at=(run:IdeRun)=>run.telemetry[Math.min(index,run.telemetry.length-1)];
 const replay=at(base)?.pose&&at(test)?.pose;
 return <>
  <div className="ide-section"><span style={{color:'var(--accent)'}}>{baseLabel}倾角</span>
   <span style={{color:'var(--teal)'}}>{testLabel}倾角</span><small>°</small>
  </div>
  <ResponsiveContainer width="100%" height={180}>
   <LineChart data={data} margin={{top:10,right:12,bottom:0,left:-24}}>
    <CartesianGrid stroke="var(--line)" vertical={false}/>
    <XAxis type="number" domain={['dataMin','dataMax']} dataKey="time" tickFormatter={v=>v+'s'} fontSize={10}/>
    <YAxis fontSize={10}/><Tooltip/>
    <Line name={baseLabel} dataKey="base" stroke="var(--accent)" dot={false} isAnimationActive={false}/>
    <Line name={testLabel} dataKey="test" stroke="var(--teal)" dot={false} isAnimationActive={false}/>
    {replay&&<ReferenceLine x={time} stroke="var(--muted)"/>}
   </LineChart>
  </ResponsiveContainer>
  {replay&&<>
   <div className="ide-section">
    <button onClick={()=>{if(index===data.length-1)setIndex(0);setPlaying(!playing);}}>{playing?'暂停回放':'同步回放'}</button>
    <input aria-label="回放时间" type="range" min={0} max={data.length-1} value={index} onChange={e=>setIndex(Number(e.target.value))}/>
    <small>{time.toFixed(2)} s</small>
   </div>
   <div className="ide-replay">
    <div><p>{baseLabel}</p><Scene frame={at(base)}/></div>
    <div><p>{testLabel}</p><Scene frame={at(test)}/></div>
   </div>
  </>}
  <details><summary>配置差异 · {changed.length}</summary>
   <dl>{changed.map(key=><div key={key}><dt>{key}</dt>
    <dd>{readable(base.run.config[key])} → {readable(test.run.config[key])}</dd></div>)}</dl>
  </details>
 </>;
}
