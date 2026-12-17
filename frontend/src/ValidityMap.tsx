import {useState} from 'react';
import {bootstrapMean} from './labStats';
import type {Summary} from './labData';

const number=(value:number)=>Number(value.toPrecision(4));
const group=(r:Summary)=>JSON.stringify([r.study,r.model,r.device,r.standard,r.deviceDelay,r.bound,r.channel,r.unit,r.threshold,r.delay,r.tolerance,r.purpose==='测试'?'测试':'验证']);

function deviation(values:number[]){
 const mean=values.reduce((a,b)=>a+b,0)/values.length;
 return Math.sqrt(values.reduce((sum,v)=>sum+(v-mean)**2,0)/(values.length-1));
}

function evaluate(records:Summary[],calibration:Set<string>,duplicates:Set<string>){
 const usable=records.filter(r=>r.purpose!=='校准'&&r.coverage>=.9&&!r.invalid&&!r.identical&&r.count>=2&&
  !calibration.has(r.identity)&&!duplicates.has(r.id));
 const interval=bootstrapMean(usable.map(r=>r.rmse));
 const bounded=interval&&records[0].bound!==null;
 const lower=bounded?bootstrapMean(usable.map(r=>r.lower))!.lower:interval?.lower;
 const upper=bounded?bootstrapMean(usable.map(r=>r.upper))!.upper:interval?.upper;
 const state=!records.length?'未知':!interval?'证据不足':
  upper!<=records[0].threshold?'达标':lower!>records[0].threshold?'超限':'证据不足';
 return {state,interval,usable,lower,upper};
}

export default function ValidityMap({records,open}:{records:Summary[];open:(id:string)=>void}){
 const [selected,setSelected]=useState('');
 const [cell,setCell]=useState<[string,string]>();
 const groups=new Map(records.map(r=>[group(r),r]));
 const key=groups.has(selected)?selected:group(records[0]);
 const current=groups.get(key)!;
 const data=records.filter(r=>group(r)===key);
 const xs=[...new Set(data.map(r=>r.x))].sort();
 const ys=[...new Set(data.map(r=>r.y))].sort();
 const calibration=new Set(records.filter(r=>r.study===current.study&&
  (r.purpose==='校准'||(current.purpose==='测试'&&r.purpose==='验证'))).map(r=>r.identity));
 const duplicates=new Set<string>();
 const seen=new Set<string>(),trials=new Set<string>();
 for(const row of [...data].reverse()){
  if(row.purpose==='校准')continue;
  if(seen.has(row.identity)||trials.has(row.trial))duplicates.add(row.id);
  seen.add(row.identity);
  trials.add(row.trial);
 }
 const [cx,cy]=cell??[data[0].x,data[0].y];
 const at=(x:string,y:string)=>data.filter(r=>r.x===x&&r.y===y);
 const selectedRows=at(cx,cy);
 const {interval,usable,lower,upper}=evaluate(selectedRows,calibration,duplicates);
 return <section className="panel lab-block">
  <h2>可信范围地图</h2>
  <select aria-label="评估分组" value={key} onChange={e=>{setSelected(e.target.value);setCell(undefined);}}>
   {[...groups].map(([id,r])=><option key={id} value={id}>{r.study} · {r.purpose==='测试'?'测试':'验证'} · {r.model} · {r.device} · {r.standard||'双路'} · {r.channel} ≤ {r.threshold} {r.unit} · {r.delay} / {r.deviceDelay} / {r.tolerance} ms · {r.bound===null?'未声明误差':'±'+r.bound}</option>)}
  </select>
  <p>{current.standard?'模型与外部参考':'模型与实测参考'} · {current.bound===null?'仅统计重复实验差异':'纳入参考误差 ±'+current.bound+' '+current.unit+'，对每次实验的 RMSE 上下界分别重采样'}。95% Bootstrap 区间上界 ≤ {current.threshold} {current.unit} 为达标，下界超过阈值为超限。至少 3 次有效重复，配对覆盖率 ≥ 90%。</p>
  <div className="lab-overflow"><table className="lab-map"><thead><tr><th>条件 Y ＼ X</th>{xs.map(x=><th key={x}>{x}</th>)}</tr></thead>
   <tbody>{ys.map(y=><tr key={y}><th>{y}</th>{xs.map(x=>{
    const result=evaluate(at(x,y),calibration,duplicates);
    return <td key={x}><button data-state={result.state} aria-pressed={x===cx&&y===cy} onClick={()=>setCell([x,y])}>
     <b>{result.state}</b><small>{result.interval?number(result.interval.mean)+' · ':''}n = {result.usable.length}</small>
    </button></td>;
   })}</tr>)}</tbody>
  </table></div>
  <h3>{cx} · {cy}</h3>
  {interval&&<p>平均 RMSE {number(interval.mean)} {current.unit}　95% 区间 [{number(interval.lower)}, {number(interval.upper)}]</p>}
  {interval&&current.bound!==null&&<p>计入参考误差后的判定范围 [{number(lower!)}, {number(upper!)}] {current.unit}</p>}
  {usable.length>=2&&<p>实验间样本标准差 {number(deviation(usable.map(r=>r.rmse)))} {current.unit} · 最小 {number(Math.min(...usable.map(r=>r.rmse)))} · 最大 {number(Math.max(...usable.map(r=>r.rmse)))}</p>}
  {!selectedRows.length&&<p>该组合尚无实验记录。</p>}
  {selectedRows.map(r=><button className="lab-row" key={r.id} onClick={()=>open(r.id)}>
   <strong>{r.trial}</strong><span>RMSE {number(r.rmse)} {r.unit}</span>
   <span>{usable.includes(r)?'已纳入':r.purpose==='校准'?'校准集':r.identical?'两路数据相同':calibration.has(r.identity)?'与校准或验证集重合':
    duplicates.has(r.id)?'重复记录':r.invalid?'含无效行':r.count<2?'配对不足':'覆盖率低于 90%'}</span>
  </button>)}
 </section>;
}
