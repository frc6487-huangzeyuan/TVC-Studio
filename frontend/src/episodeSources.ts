import {localEpisode,parseTrace,simulation,type Episode} from './deviceTrace';
import type {Summary} from './types';

export type RecordInfo={id:string;count:number;status:string};
type Loaded={data:Episode;buildId?:string};
type Adapter={
 title:string;
 options:(runs:Summary[],records:RecordInfo[])=>{id:string;label:string;disabled?:boolean}[];
 read:(id:string,signal:AbortSignal)=>Promise<Loaded>;
};

async function request(path:string,signal:AbortSignal){
 const response=await fetch(path,{signal});
 if(!response.ok||!response.body)throw new Error('读取记录失败，请刷新列表。');
 return response;
}

export const adapters:Record<string,Adapter>={
 sim:{
  title:'仿真测试',
  options:runs=>runs.map(r=>({id:r.id,label:'仿真 · '+r.created_at+' · '+r.controller.slice(0,7)})),
  async read(id,signal){
   const response=await request('/api/runs/'+encodeURIComponent(id),signal);
   const result=await response.json();
   return {data:simulation('仿真 · '+id,result.telemetry),buildId:result.run.build?.id};
  }
 },
 dev:{
  title:'实物采集',
  options:(_,records)=>records.map(r=>({
   id:r.id,disabled:r.status==='recording'||!r.count,
   label:'实测 · '+r.id+' · '+(r.status==='recording'?'采集中':r.count+' 帧')
  })),
  async read(id,signal){
   const response=await request('/api/real/records/'+encodeURIComponent(id)+'/jsonl',signal);
   return {data:await parseTrace(response.body!,signal,'实测 · '+id)};
  }
 }
};

export async function loadEpisode(key:string,signal:AbortSignal,file?:File):Promise<Loaded>{
 if(file)return {data:await localEpisode(file,signal)};
 const split=key.indexOf(':');
 const adapter=adapters[key.slice(0,split)];
 if(!adapter||split<1)throw new Error('无法识别记录来源。');
 return adapter.read(key.slice(split+1),signal);
}
