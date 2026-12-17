import {channels,localEpisode,type Signal} from './deviceTrace';
import {parseLabCsv} from './labCsv';
import {compareSeries,type Point} from './labStats';

export type Dataset={name:string;raw:string;source:string};
export type Series={name:string;unit:string;points:Point[]};
export type Loaded=Dataset&{series:Series[];invalid:number;model?:string};
export type Details={
 study:string;model:string;device:string;trial:string;x:string;y:string;
 standard:string;deviceDelay:number;bound:number|null;
  dataKind?:'measured'|'synthetic'|'unclassified';
 purpose:'校准'|'验证'|'测试';notes:string;delay:number;tolerance:number;threshold:number;
};
export type Trial=Details&{
 format:'studio.study.v1'|'studio.study.v2';external?:Dataset;id:string;created:string;
 prediction:Dataset;reference:Dataset;channel:string;unit:string;
};
export type Summary=Omit<Trial,'prediction'|'reference'|'external'>&{
 lower:number;upper:number;rmse:number;coverage:number;count:number;identity:string;invalid:number;identical:boolean;
};
export const seriesKey=(series:Series)=>JSON.stringify([series.name,series.unit]);

export async function decode(dataset:Dataset):Promise<Loaded>{
 const {name,raw,source}=dataset;
 if(/\.csv$/i.test(name))return {...dataset,series:parseLabCsv(raw),invalid:0};
 let content=raw,model;
 if(source.startsWith('sim:')){
  const result=JSON.parse(raw);
  content=JSON.stringify(result.telemetry);
  model=result.run?.build?.fingerprint;
 }
 const episode=await localEpisode(new File([content],name),new AbortController().signal);
 const series=(Object.keys(channels) as Signal[]).map(key=>({
  ...channels[key],points:episode.rows.map(row=>({time:row.time,value:row[key]}))
 }));
 return {...dataset,model,series,invalid:episode.invalid};
}

export async function readDataset(source:string,file?:File):Promise<Loaded>{
 if(file)return decode({source:'file',name:file.name,raw:await file.text()});
 const id=encodeURIComponent(source.slice(4));
 const sim=source.startsWith('sim:');
 const response=await fetch(sim?'/api/runs/'+id:'/api/real/records/'+id+'/jsonl');
 if(!response.ok)throw new Error('读取失败，请刷新记录列表。');
 return decode({source,name:source.slice(4)+(sim?'.json':'.jsonl'),raw:await response.text()});
}

export function quality(points:Point[]){
 const gaps=points.slice(1).map((point,i)=>point.time-points[i].time).sort((a,b)=>a-b);
 const middle=Math.floor(gaps.length/2);
 const median=!gaps.length?undefined:gaps.length%2?gaps[middle]:(gaps[middle-1]+gaps[middle])/2;
 const events:{time:number;issue:string}[]=[];
 points.forEach((p,i)=>{
  if(p.value===null)events.push({time:p.time,issue:'缺少观测值'});
  if(i&&median&&p.time-points[i-1].time>3*median){
   events.push({time:p.time,issue:'采样间断 '+Number(((p.time-points[i-1].time)*1000).toPrecision(5))+' ms'});
  }
 });
 return {missing:points.filter(p=>p.value===null).length,median,
  events,gaps:median?gaps.filter(gap=>gap>3*median).length:0,duration:points.at(-1)!.time-points[0].time};
}

export function summarize(trial:Trial,prediction:Loaded,reference:Loaded,external?:Loaded):Summary{
 const {prediction:input,reference:output,external:third,...meta}=trial;
 const match=(s:Series)=>s.name===trial.channel&&s.unit===trial.unit;
 const a=prediction.series.find(match),b=(external??reference).series.find(match);
 const device=external?reference.series.find(match):undefined;
 if(!a||!b||(external&&!device))throw new Error('记录缺少相同名称和单位的通道。');
 const stats=compareSeries(a.points,b.points,trial.delay,trial.tolerance,device?.points,trial.deviceDelay,trial.bound??0);
 const identity=JSON.stringify(b.points.map(p=>[p.time,p.value]));
 if(stats.rmse===null||!Number.isFinite(stats.rmse))throw new Error('没有可归档的有效配对。');
 if(device&&identity===JSON.stringify(device.points.map(p=>[p.time,p.value])))throw new Error('外部参考与设备观测完全相同，请核对数据来源。');
 return {...meta,lower:stats.lower!,upper:stats.upper!,rmse:stats.rmse,coverage:stats.coverage,count:stats.pairs.length,
  invalid:prediction.invalid+reference.invalid+(external?.invalid??0),
  identity:(external?'external:':'device:')+identity,identical:identity===JSON.stringify(a.points.map(p=>[p.time,p.value]))};
}

export async function unpack(trial:Trial){
 if(!trial?.prediction||!trial?.reference||![trial.prediction,trial.reference].every(d=>typeof d.raw==='string'&&typeof d.name==='string'&&typeof d.source==='string'))throw new Error('实验包缺少原始数据。');
 if(trial.format==='studio.study.v1'){
   trial={...trial,external:undefined,standard:'',deviceDelay:0,bound:null,dataKind:trial.dataKind??'unclassified'};
 }else if(trial.format!=='studio.study.v2'||typeof trial.standard!=='string'||
  (trial.bound!==null&&(!Number.isFinite(trial.bound)||trial.bound<0))||!Number.isFinite(trial.deviceDelay)||
  (!!trial.external!==!!trial.standard.trim())||
  (trial.external&&![trial.external.name,trial.external.source,trial.external.raw].every(v=>typeof v==='string'&&v.length))){
  throw new Error('实验包的参考测量信息不完整。');
 }
 if(!Number.isFinite(trial.delay)||
  !Number.isFinite(trial.tolerance)||trial.tolerance<0||!Number.isFinite(trial.threshold)||trial.threshold<=0||
   (trial.dataKind!==undefined&&!['measured','synthetic','unclassified'].includes(trial.dataKind))||
  !['校准','验证','测试'].includes(trial.purpose)||typeof trial.notes!=='string'||
  ![trial.id,trial.created,trial.study,trial.model,trial.device,trial.trial,trial.x,trial.y,trial.channel].every(s=>typeof s==='string'&&s.trim())||
  typeof trial.unit!=='string'||!Number.isFinite(Date.parse(trial.created)))throw new Error('实验包格式或参数无效。');
 const [a,b,c]=await Promise.all([decode(trial.prediction),decode(trial.reference),trial.external?decode(trial.external):undefined]);
 return {a,b,c,trial,summary:summarize(trial,a,b,c)};
}

function database(){
 return new Promise<IDBDatabase>((resolve,reject)=>{
  const request=indexedDB.open('studio.research',1);
  request.onupgradeneeded=()=>request.result.createObjectStore('trials',{keyPath:'id'});
  request.onsuccess=()=>resolve(request.result);
  request.onerror=()=>reject(request.error);
 });
}

export async function archive<T>(action:(store:IDBObjectStore)=>IDBRequest<T>){
 const db=await database();
 try{
  return await new Promise<T>((resolve,reject)=>{
   const tx=db.transaction('trials','readonly');
   const request=action(tx.objectStore('trials'));
   tx.oncomplete=()=>resolve(request.result);
   tx.onabort=()=>reject(tx.error);
  });
 }finally{db.close();}
}

export async function storeTrials(rows:Trial[]){
 const db=await database();
 try{
  await new Promise<void>((resolve,reject)=>{
   const tx=db.transaction('trials','readwrite');
   tx.oncomplete=()=>resolve();
   tx.onabort=()=>reject(tx.error);
   const store=tx.objectStore('trials');
   for(const row of rows)store.add(row);
  });
 }finally{db.close();}
}

export function download(name:string,text:string){
 const anchor=document.createElement('a');
 anchor.href=URL.createObjectURL(new Blob([text],{type:'text/plain;charset=utf-8'}));
 anchor.download=name;
 anchor.click();
 setTimeout(()=>URL.revokeObjectURL(anchor.href),2000);
}
