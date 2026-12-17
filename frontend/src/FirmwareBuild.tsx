import {useEffect,useState} from 'react';
import {Cpu,Download,LoaderCircle} from 'lucide-react';
type State={status:string;id?:string;project_path?:string;firmware?:string;message?:string;log?:string;seconds?:number;elapsed_s?:number;phase?:string;output_dir?:string;source_current?:boolean;artifacts?:{name:string;bytes:number}[]};
async function api(path:string,body?:unknown){const r=await fetch(path,body===undefined?undefined:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});const s=await r.json();if(!r.ok)throw Error(s.detail||'固件编译服务失败');return s;}
export default function FirmwareBuild({projectPath,revision}:{projectPath?:string;revision:number}){
 const [state,setState]=useState<State>({status:'ready'}),[error,setError]=useState(''),[starting,setStarting]=useState(false);
 useEffect(()=>{let disposed=false,timer:ReturnType<typeof setTimeout>;const poll=async()=>{try{const s=await api('/api/firmware/build');if(disposed)return;setError('');setState(s);if(s.status==='running')timer=setTimeout(poll,1000);}catch(e){if(!disposed){setError(e instanceof Error?e.message:String(e));timer=setTimeout(poll,3000);}}};void poll();return()=>{disposed=true;clearTimeout(timer);};},[projectPath,revision,state.status==='running']);
 const start=async()=>{if(!projectPath)return;setStarting(true);setError('');try{setState(await api('/api/firmware/build',{path:projectPath}));}catch(e){setError(e instanceof Error?e.message:String(e));}finally{setStarting(false);}};
 const running=state.status==='running';
 return <section className="panel firmware-build"><div className="page-heading"><div><h2>ESP32 固件编译</h2><p>仅编译，不烧录</p></div><button className="button primary" disabled={!projectPath||running||starting} onClick={()=>void start()}>{running||starting?<LoaderCircle className="spin" size={15}/>:<Cpu size={15}/>} {running||starting?'正在编译 ESP32…':'编译 ESP32 固件'}</button></div>
  <p className="field-note">ESP32-S3 · 16 MB Flash · OPI PSRAM · 原生 USB CDC</p>
  {error&&<p className="tuning-inline-error" role="alert">{error}</p>}
  {state.message&&<p className={state.status==='error'?'tuning-inline-error':'field-note'} role="status">{state.message}{state.seconds!==undefined?` · ${state.seconds}s`:''}</p>}
  {running&&<div className="build-progress" role="status"><LoaderCircle className="spin" size={15}/><span>{state.phase||'准备编译环境'} · 已用 {Math.floor(state.elapsed_s||0)} 秒</span></div>}
  {state.project_path&&<p className="field-note">编译工程：{state.project_path}{state.firmware?` · ${state.firmware}`:''}</p>}
  {state.status==='completed'&&state.source_current===false&&<p className="tuning-inline-error">源码已变化，此固件不再对应当前源码，请重新编译。</p>}
  {state.output_dir&&<p className="field-note">输出目录：{state.output_dir}</p>}
  {!!state.artifacts?.length&&<div className="firmware-artifacts">{state.artifacts.map(f=><a key={f.name} className="button secondary compact" href={`/api/firmware/build/${encodeURIComponent(state.id!)}/${encodeURIComponent(f.name)}`}><Download size={13}/>{f.name} · {(f.bytes/1024).toFixed(1)} KB</a>)}</div>}
  {state.log&&<details open={running||state.status==='error'}><summary>编译日志</summary><pre className="firmware-log" role="log">{state.log}</pre></details>}
 </section>;
}
