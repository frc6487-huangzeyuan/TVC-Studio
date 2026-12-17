import {deviceTilt} from './devicePose';
import type {Frame} from './types';

export const traceChannel='studio.deviceTrace.v1';
export const channels={
 tilt:{name:'总倾角',unit:'°'},
 rate:{name:'角速度模长',unit:'°/s'},
 acceleration:{name:'加速度模长',unit:'g'},
 cg_x:{name:'等效重心 X 偏移',unit:'mm'},
 cg_y:{name:'等效重心 Y 偏移',unit:'mm'}
};
export type Signal=keyof typeof channels;
export type Sample={time:number;angles?:[number,number];pose?:Frame['pose']} & Record<Signal,number|null>;
export type Episode={label:string;rows:Sample[];invalid:number};
type Packet={
 v:number;type:string;t_us:number;boot:string;firmware:string;
 world?:{valid?:boolean;r_bw?:number[];reference_id?:number|string;gyro_body_dps?:number[];a_body_g?:number[]};
 control?:{cg_estimate?:{x_mm?:number|null;y_mm?:number|null}};
};
export type Reading={point:Sample;reference:string;firmware:string};

function magnitude(v?:number[]){
 return Array.isArray(v)&&v.length===3&&v.every(Number.isFinite)?Math.hypot(...v):null;
}

export function reading(packet:Packet):Reading|null{
 if(packet?.v!==10||packet.type!=='telemetry'||!Number.isSafeInteger(packet.t_us)||packet.t_us<0||
    typeof packet.boot!=='string'||typeof packet.firmware!=='string')return null;
 const world=packet.world;
 const angles=deviceTilt(world?.valid===true,world?.r_bw)??undefined;
 // 按机体竖轴与世界竖轴的夹角与仿真总倾角对齐，控制误差不作为实测姿态。
 const tilt=angles?Math.acos(Math.max(-1,Math.min(1,Math.cos(angles[0])*Math.cos(angles[1]))))*180/Math.PI:null;
 const point={
  time:packet.t_us/1e6,tilt,angles,
  rate:world?.valid?magnitude(world.gyro_body_dps):null,
  acceleration:world?.valid?magnitude(world.a_body_g):null,
  cg_x:Number.isFinite(packet.control?.cg_estimate?.x_mm)?packet.control!.cg_estimate!.x_mm!:null,
  cg_y:Number.isFinite(packet.control?.cg_estimate?.y_mm)?packet.control!.cg_estimate!.y_mm!:null
 };
 return {point,firmware:packet.firmware,reference:packet.boot+':'+(world?.reference_id??'')};
}

export function simulation(label:string,frames:Frame[]):Episode{
 const rows=frames.map(f=>({
  time:f.time,tilt:Number.isFinite(f.tilt)?f.tilt!:null,
  rate:magnitude(f.gyro),acceleration:magnitude(f.accel),pose:f.pose,
  cg_x:Number.isFinite(f.cg_estimate?.x_mm)?f.cg_estimate!.x_mm!:null,
  cg_y:Number.isFinite(f.cg_estimate?.y_mm)?f.cg_estimate!.y_mm!:null
 }));
 return episode(label,rows);
}

function episode(label:string,rows:Sample[],invalid=0):Episode{
 if(!rows.length)throw new Error('记录中没有可回放的帧。');
 const vector=(value:unknown,n:number)=>Array.isArray(value)&&value.length===n&&value.every(Number.isFinite);
 const bodies=new Set(['base','outer_frame','rocket_body','azimuth_stage','thrust_unit','cg_slider']);
 for(const [i,row] of rows.entries()){
  if(row.pose!=null&&(!Array.isArray(row.pose)||row.pose.some(body=>!bodies.has(body?.name)||
     !vector(body.position,3)||!vector(body.quaternion,4))))throw new Error('记录的三维姿态格式无效。');
  if(!Number.isFinite(row.time)||row.time<0||(i>0&&row.time<=rows[i-1].time)){
   throw new Error('时间戳必须为严格递增的非负秒数。');
  }
 }
 return {label,rows,invalid};
}

export async function parseTrace(data:ReadableStream<Uint8Array>,signal:AbortSignal,label:string){
 const reader=data.getReader();
 const decoder=new TextDecoder();
 const rows:Sample[]=[];
 let rest='',invalid=0,first:Reading|undefined;
 function append(line:string){
  if(!line.trim())return;
  let entry;
  try{
   const row=JSON.parse(line);
   entry=reading(row?.packet??row);
  }catch{invalid++;return;}
  if(!entry){invalid++;return;}
  first??=entry;
  if(first.reference!==entry.reference||first.firmware!==entry.firmware){
   throw new Error('设备或参考系发生切换，请选择同一参考系的连续片段。');
  }
  rows.push({...entry.point,time:entry.point.time-first.point.time});
 }
 const cancel=()=>{void reader.cancel().catch(()=>{});};
 signal.addEventListener('abort',cancel);
 try{
  while(!signal.aborted){
   const {done,value}=await reader.read();
   if(done)break;
   const lines=(rest+decoder.decode(value,{stream:true})).split('\n');
   rest=lines.pop()!;
   for(const line of lines)append(line);
  }
  signal.throwIfAborted();
  append(rest+decoder.decode());
  if(!first)throw new Error('未找到协议 10 遥测帧，请选择工作台的 JSONL 文件。');
  return episode(label+' · '+first.firmware,rows,invalid);
 }finally{
  signal.removeEventListener('abort',cancel);
  cancel();
 }
}

export async function localEpisode(file:File,signal:AbortSignal){
 const label='文件 · '+file.name;
 if(/\.(jsonl|ndjson)$/i.test(file.name))return parseTrace(file.stream(),signal,label);
 const data=JSON.parse(await file.text());
 if(Array.isArray(data)&&data.every(f=>f?.kind==='frame'))return simulation(label,data);
 if(data?.format!=='studio.episode.v1'||!Array.isArray(data.rows))throw new Error('请选择回放导出的 JSON、仿真 telemetry.json 或实测 JSONL。');
 const rows=data.rows.map((r:Sample)=>{
  for(const key of Object.keys(channels) as Signal[]){
   if(r?.[key]!=null&&!Number.isFinite(r[key]))throw new Error('通道数值无效：'+key);
  }
  const angles=r?.angles;
  if(angles!=null&&(!Array.isArray(angles)||angles.length!==2||!angles.every(Number.isFinite)))throw new Error('记录姿态无效。');
  return {time:r?.time,tilt:r?.tilt??null,rate:r?.rate??null,acceleration:r?.acceleration??null,angles,pose:r?.pose};
 });
 return episode(label,rows);
}

export function nearest<T extends {time:number}>(rows:T[],time:number,tolerance=.05){
 if(!rows.length||time<rows[0].time-1e-6||time>rows[rows.length-1].time+1e-6)return;
 let lo=0,hi=rows.length-1;
 while(lo<hi){
  const mid=Math.floor((lo+hi)/2);
  if(rows[mid].time<time)lo=mid+1;
  else hi=mid;
 }
 const index=lo>0&&time-rows[lo-1].time<rows[lo].time-time?lo-1:lo;
 const closest=rows[index];
 if(Math.abs(closest.time-time)<=tolerance+1e-9)return closest;
}

export function pairTrace(rows:Sample[],other:Sample[],offset:number,key:Signal){
 let count=0,squares=0,peak=0;
 const chart:{time:number;a:number|null;b:number|null}[]=[];
 const stride=Math.max(1,Math.ceil(rows.length/2200));
 let gap=false;
 for(const [i,row] of rows.entries()){
  const time=row.time;
  const a=row[key],b=nearest(other,time-offset)?.[key]??null;
  if(i&&time-rows[i-1].time>.25)chart.push({time:time-.001,a:null,b:null});
  if(a!==null&&b!==null){
   const diff=a-b;
   count++;squares+=diff*diff;peak=Math.max(peak,Math.abs(diff));
  }
  const missing=a===null||(other.length>0&&b===null);
  if(i%stride===0||i===rows.length-1||missing!==gap)chart.push({time,a,b});
  gap=missing;
 }
 return {chart,count,rms:count?Math.sqrt(squares/count):null,peak:count?peak:null};
}
