import {useEffect,useMemo,useRef,useState} from 'react';
import {createPortal} from 'react-dom';
import {AlertTriangle,ExternalLink,Bug,ChevronDown,ChevronUp,Code2,Columns2,FileDiff,FolderOpen,LoaderCircle,PanelLeft,PanelRight,Pause,Play,RefreshCw,Save,SaveAll,SkipForward,Square,Terminal,X} from 'lucide-react';
import {applyAppearance,type Change,type Preferences} from './appearance';
import {chartSample} from './types';
import type {Build,Config,Frame,Project,Sample,Summary} from './types';
import type {Issue} from './ideLanguage';
import IdeEditor from './IdeEditor';
import type {Breakpoint,EditorHandle,Files,Target} from './IdeEditor';
import Scene from './Scene';
import IdeReplay from './IdeReplay';
import IdeCompare,{type IdeRun} from './IdeCompare';
import IdeConstants,{DebugValues} from './IdeConstants';
import IdeGit from './IdeGit';
import IdeDependencyTree from './IdeDependencyTree';
import './ide.css';

type Props={
 project:Project; build:Build|null; config:Config; frame:Frame|null; points:Sample[]; runs:Summary[];
 prefs:Preferences; change:Change; dark:boolean; connected:boolean; locked:boolean; activeRun:boolean; initialReplay:string;
 api:(path:string,body?:unknown)=>Promise<any>;
 compiled:(result:{project:Project;build:Build;build_current:boolean},started:boolean)=>void;
 saved:(project:Project)=>void; manage:()=>void; report:(id:string)=>void;
 action:(name:string)=>void; setBusy:(active:boolean)=>void;
 Chart:React.ComponentType<{points:Sample[];height:number;mode?:string;unit?:string}>;
};
type Workspace={files:Files;uri:string};
type Draft={version:string;text:string};
type Session={active?:string;tabs?:string[];drafts?:Record<string,Draft>;changed?:string[];originals?:Record<string,string>;positions?:Record<string,{lineNumber:number;column:number}>};
type DebugStop={stack:(Target&{name:string})[];locals:string;watches:Record<string,string>};
type Snapshot={id:string;files:Record<string,string>};
type Analysis={files:number;units:number;version:string;findings:{file:string;line:number;column:number;severity:string;id:string;message:string}[];dependencies:{file:string;line:number;include:string;target:string|null;kind:string}[]};
const number=(value?:number|null)=>value==null?'—':value.toFixed(2);
const message=(e:unknown)=>e instanceof Error?e.message:String(e);

function diagnosticLines(log:string,files:Files){
 const markers:Issue[]=[];
 for(const line of log.split('\n')){
  const m=line.match(/^(.+?):(\d+):(\d+):\s*(fatal error|error|warning):\s*(.*)$/);
  if(!m)continue;
  const path=m[1].replaceAll('\\','/').toLowerCase();
  const file=Object.keys(files).sort((a,b)=>b.length-a.length).find(name=>path.endsWith('/'+name.toLowerCase())||path===name.toLowerCase());
  if(file)markers.push({file,line:Number(m[2]),column:Number(m[3]),message:m[5],error:m[4]!=='warning'});
 }
 return markers;
}

export default function FlightIde(props:Props){
 const {project,config,frame,activeRun,api,build,connected,locked,runs}=props;
 const key='studio.ide:'+project.path;
 const [workspace,setWorkspace]=useState<Workspace|null>(null);
 const [tabs,setTabs]=useState<string[]>([]),[active,setActive]=useState('');
 const [rev,setRev]=useState(0),[reload,setReload]=useState(0);
 const [status,setStatus]=useState('正在读取工程'),[error,setError]=useState(''),[busy,setTask]=useState('');
 const [markers,setMarkers]=useState<Issue[]>([]),[issues,setIssues]=useState<Record<string,Issue[]>>({});
 const [language,setLanguage]=useState('clangd …');
 const [panel,setPanel]=useState<'output'|'issues'|'analysis'|'constants'|'git'|'closed'>('output');
 const [analysis,setAnalysis]=useState<Analysis|null>(null),[analyzing,setAnalyzing]=useState(false),[analysisError,setAnalysisError]=useState('');
 const [sidebar,setSidebar]=useState(()=>window.innerWidth>630),[right,setRight]=useState(true);
 const [split,setSplit]=useState('');
 const [popup,setPopup]=useState<Window|null>(null);
 const [logFilter,setLogFilter]=useState('');
 const [scenario,setScenario]=useState('current');
 const [replay,setReplay]=useState({id:props.initialReplay});
 const [view,setView]=useState(props.initialReplay?'replay':'simulation'),[compare,setCompare]=useState(false);
 const [snapshot,setSnapshot]=useState<Snapshot|null>(null);
 const [baseline,setBaseline]=useState<IdeRun|null>(null);
 const [test,setTest]=useState<IdeRun|null>(null);
 const {prefs,change}=props;
 const {editorTheme}=prefs;
 const [breaks,setBreaks]=useState<Breakpoint[]>([]);
 const [watch,setWatch]=useState('');
 const [stop,setStop]=useState<DebugStop|null>(null);
 const [sampling,setSampling]=useState(false);
 const [sample,setSample]=useState<{current:DebugStop;previous?:DebugStop;count:number}>();
 const last=sample?.current;
 const previous=sample?.previous;
 const [restart,setRestart]=useState(false);
 const [debugging,setDebugging]=useState(false);
 const debuggerSocket=useRef<WebSocket|null>(null);
 const hasSketch=project.adapter==='tvc'&&project.files.some(file=>file.path===project.name+'.ino');
 const [mode,setMode]=useState(hasSketch?'sil':'quick');
 const [duration,setDuration]=useState(String(config.duration_s)),[realtime,setRealtime]=useState(config.realtime);
 const [log,setLog]=useState('');
 const host=useRef<EditorHandle|null>(null),layout=useRef<HTMLDivElement>(null);
 const changed=useRef(new Map<string,string>()),doing=useRef(false);
 const positions=useRef<NonNullable<Session['positions']>>({});
 const files=workspace?.files??{};
 const file=files[active];
 const dirty=Object.keys(files).filter(name=>files[name].content!==files[name].text);
 const diagnostics=[...markers,...Object.values(issues).flat()];
 const paused=frame?.status==='paused';
 async function analyzeFirmware(){
  setPanel('analysis');setAnalyzing(true);setAnalysisError('');setAnalysis(null);
  try{setAnalysis(await api('/ide/analyze',{project:project.path,files:Object.fromEntries(Object.entries(files).map(([name,file])=>[name,file.text]))}));}
  catch(reason){setAnalysisError(message(reason));}finally{setAnalyzing(false);}
 }
 const running=frame?.status==='running';
 const canBuild=connected&&!locked&&!busy&&!debugging&&project.supported;
 const validDuration=Number(duration)>=1&&Number(duration)<=180;
 useEffect(()=>{
  if(!popup)return;
  const close=()=>setPopup(null);
  popup.addEventListener('pagehide',close);
  return ()=>{popup.removeEventListener('pagehide',close);popup.close();};
 },[popup]);
 useEffect(()=>{
  if(popup&&!popup.closed)applyAppearance(popup.document,prefs,props.dark);
 },[popup,prefs,props.dark]);
 function detach(){
  if(popup){setPopup(null);return;}
  const child=window.open('','_blank','popup,width=620,height=860');
  if(!child){failure('浏览器阻止了测试窗口，请允许本地弹窗。');return;}
  child.document.title='仿真测试 · '+project.name;
  document.querySelectorAll('link[rel=stylesheet],style').forEach(node=>child.document.head.append(node.cloneNode(true)));
  child.document.body.className='flight-ide ide-window';
  setRight(true);setPopup(child);
 }
 const [chartMode,setChartMode]=useState('attitude');
 const testId=activeRun?undefined:frame?.summary?.id||(view==='compare'&&baseline?runs[0]?.id:undefined);
 const currentTest=test&&testId===test.summary.id?test:null;
 const recorded=useMemo(()=>currentTest?.telemetry.map(chartSample),[currentTest]);
 useEffect(()=>{
  if(!testId||currentTest)return;
  let ignore=false;
  api('/runs/'+testId).then(result=>{if(!ignore)setTest(result);}).catch(e=>{if(!ignore)setError(message(e));});
  return ()=>{ignore=true;};
 },[testId,currentTest]);
 const remember=useRef<()=>boolean>(()=>true);
 remember.current=()=>{
  if(!workspace)return true;
  const drafts:Record<string,Draft>={};
  for(const [name,source] of Object.entries(files)){
   if(source.text!==source.content)drafts[name]={version:source.conflict?'conflict':source.version,text:source.text};
  }
  const position=host.current?.position();
  if(position)positions.current[active]=position;
  try{
   localStorage.setItem(key,JSON.stringify({active,tabs,drafts,originals:Object.fromEntries(changed.current),positions:positions.current}));
   return true;
  }catch{setError('草稿存储空间不足，请保存文件后再离开。');return false;}
 };
 useEffect(()=>{
  let disposed=false;
  api('/ide/workspace',{path:project.path}).then((data:Workspace)=>{
   if(disposed)return;
   const state:Session=JSON.parse(localStorage.getItem(key)||'{}');
   const missing=Object.keys(state.drafts||{}).filter(name=>!data.files[name]);
   if(missing.length)throw new Error('磁盘上找不到以下草稿的原文件，请恢复文件再刷新：'+missing.join('、'));
   for(const [name,source] of Object.entries(data.files)){
    const draft=state.drafts?.[name];
    source.text=draft?.text??source.content;
    source.conflict=!!draft&&draft.version!==source.version&&source.text!==source.content;
   }
   const names=Object.keys(data.files);
   const selected=[state.active,'sim_controller.cpp','GimbalControl.h',names[0]].find(name=>name&&data.files[name]);
   if(!selected)throw new Error('当前工程没有可编辑的源文件。');
   const opened=new Set((state.tabs||[]).filter(name=>data.files[name]));
   for(const name of Object.keys(state.drafts||{}))if(data.files[name])opened.add(name);
   opened.add(selected);
   positions.current=state.positions||{};
   const originals=Object.entries(state.originals||{}).filter(([name,version])=>
    data.files[name]&&data.files[name].version!==version);
   changed.current=new Map(originals);
   for(const name of state.changed||[])if(data.files[name])changed.current.set(name,'');
   setTabs([...opened]);setActive(selected);setWorkspace(data);setIssues({});setMarkers([]);
   setStatus('已载入 '+names.length+' 个文件');setError('');setLog('');setPanel('output');setCompare(false);setSplit('');setSnapshot(null);
  }).catch(e=>{if(!disposed)failure(e);}).finally(()=>{
   if(!disposed&&reload){doing.current=false;setTask('');props.setBusy(false);}
  });
  return ()=>{disposed=true;};
 },[key,reload]);
 useEffect(()=>{
  const timer=setTimeout(()=>remember.current(),350);
  return ()=>clearTimeout(timer);
 },[rev,active,tabs]);
 useEffect(()=>{
  const persist=()=>remember.current();
  window.addEventListener('pagehide',persist);
  return ()=>{debuggerSocket.current?.close();persist();window.removeEventListener('pagehide',persist);};
 },[]);
 const update=()=>{setRev(v=>v+1);setMarkers([]);};
 function open(name:string){
  if(window.innerWidth<=630&&active&&name!==active)setSidebar(false);
  setActive(name);setTabs(prev=>prev.includes(name)?prev:[...prev,name]);
  if(name!==active)setCompare(false);
 }
 function close(name:string){
  if(files[name].text!==files[name].content){
   if(!window.confirm('放弃 '+name+' 的未保存更改？'))return;
   host.current?.update(name,files[name].content);files[name].conflict=false;
  }
  if(tabs.length===1)return;
  const rest=tabs.filter(tab=>tab!==name);
  if(split===name)setSplit('');
  if(name===active)open(rest.at(-1)!);
  setTabs(rest);
 }
 function failure(reason:unknown){
  const text=message(reason);
  const [title,...details]=text.split('\n');
  setError(title);setLog(details.join('\n'));setLogFilter('');
  const items=diagnosticLines(text,files);
  setMarkers(items);setPanel(items.length?'issues':'output');
  if(items.length){setCompare(false);host.current?.jump(items[0]);}
 }
 async function perform(label:string,fn:()=>Promise<void>){
  if(doing.current)return;
  doing.current=true;setTask(label);props.setBusy(true);setError('');setLogFilter('');
  try{await fn();}catch(e){failure(e);}
  finally{doing.current=false;setTask('');props.setBusy(false);remember.current();}
 }
 async function save(names:string[]){
  if(!names.length)return;
  const conflict=names.find(name=>files[name].conflict);
  if(conflict){host.current?.jump({file:conflict});throw new Error('请先处理 '+conflict+' 的外部修改冲突。');}
  const edits=names.map(name=>({file:name,version:files[name].version,content:files[name].text}));
  const result=await api('/ide/save',{project:project.path,edits});
  for(const edit of edits){
   const source=files[edit.file];
   const original=changed.current.get(edit.file)??edit.version;
   source.content=edit.content;source.version=result.versions[edit.file];
   if(source.version===original)changed.current.delete(edit.file);
   else changed.current.set(edit.file,original);
  }
  props.saved(result.project);update();remember.current();
  setStatus('已保存 '+names.length+' 个文件');setLog(names.join('\n'));
 }
 function saveFiles(all:boolean){
  const focused=host.current?.focused()||active;
  const names=all?dirty:dirty.filter(name=>name===focused);
  if(debugging)return;
  if(names.length)void perform('保存中',()=>save(names));
 }
 function format(){
  if(!file||compare||debugging)return;
  void perform('格式化',async()=>{
   const {content}=await api('/ide/format',{content:file.text});
   host.current?.update(active,content);
   setStatus('AStyle · 已格式化');setLog('');setPanel('output');
  });
 }
 function toggleBreakpoint(name:string,line:number){
  if(debugging||busy)return;
  const existing=breaks.find(item=>item.file===name&&item.line===line);
  setBreaks(existing?breaks.filter(item=>item!==existing):[...breaks,{file:name,line,condition:''}]);
  setRight(true);setView('debug');
 }
 useEffect(()=>{
  if(!sampling||!stop||!debugging)return;
  const timer=window.setTimeout(()=>resumeDebug('continue',true),200);
  return ()=>window.clearTimeout(timer);
 },[sampling,stop,debugging]);
 function resumeDebug(command:string,automatic=false){
  if(!automatic)setSampling(false);
  if(debuggerSocket.current?.readyState!==WebSocket.OPEN)return;
  debuggerSocket.current.send(command);setStop(null);
  setStatus('GDB · 运行中');
 }
 function debug(){
  if(!canBuild||mode!=='quick'||!breaks.length||!validDuration)return;
  void perform('准备调试',async()=>{
   await save(dirty);
   const ws=new WebSocket('ws://'+location.host+'/api/ide/debug');
   debuggerSocket.current=ws;setStop(null);setSample(undefined);setDebugging(true);
   setCompare(false);setView('debug');setPanel('output');setStatus('GDB · 正在编译调试快照');setLog('');
   ws.onopen=()=>ws.send(JSON.stringify({
    project:project.path,versions:Object.fromEntries(Object.entries(files).map(([name,item])=>[name,item.version])),
    changed:[...changed.current.keys()],mode,breaks,watches:watch.split(',').map(s=>s.trim()).filter(Boolean),
    run:experiment()
   }));
   ws.onmessage=event=>{
    const result=JSON.parse(event.data);
    if(result.error){setSampling(false);failure(result.error);return;}
    if(result.finished){setStatus('GDB · '+result.finished);return;}
    setSample(old=>({current:result,previous:old?.current,count:(old?.count??0)+1}));
    setStop(result);setStatus('GDB · 已暂停');
    if(result.stack[0])host.current?.jump(result.stack[0]);
   };
   ws.onclose=event=>{
    debuggerSocket.current=null;setSampling(false);setDebugging(false);setStop(null);
    if(!event.wasClean)setError('调试连接已中断。');
   };
  });
 }
 function experiment(){
  const pose=scenario==='current'?{}:{
   initial_x_deg:scenario==='x'||scenario==='xy'?5:0,
   initial_y_deg:scenario==='y'||scenario==='xy'?5:0
  };
  return {...config,...pose,duration_s:Number(duration),realtime,neural_policy_id:null,
   ...(mode==='sil'?{use_truth:false,control_law:'pid'}:{})};
 }
 async function prepareSil(){
  let fw=await api('/firmware/build');
  if(fw.status==='completed'&&fw.project_path===project.path&&fw.source_current)return;
  if(fw.status!=='running')fw=await api('/firmware/build',{path:project.path});
  if(fw.project_path!==project.path)throw new Error('其他工程正在编译固件。');
  const job=fw.id;
  while(fw.status==='running'){
   setStatus('ESP32 · '+(fw.phase||'准备编译')+' · '+Math.floor(fw.elapsed_s||0)+' s');
   await new Promise(resolve=>setTimeout(resolve,900));
   fw=await api('/firmware/build');
   if(fw.id!==job)throw new Error('编译任务已切换，请重试。');
  }
  if(fw.status!=='completed'||!fw.source_current)throw new Error([fw.message,fw.log].join('\n'));
  setStatus('正在编译完整 .ino 源码仿真');
 }
 function compile(run:boolean){
  if(!canBuild||!file||run&&!validDuration)return;
  void perform(run?'准备测试':'编译中',async()=>{
   setPanel('output');setCompare(false);setMarkers([]);
   await save(dirty);
   setStatus('正在检查编译快照');setLog('');
   const versions=Object.fromEntries(Object.entries(files).map(([name,item])=>[name,item.version]));
   const request={project:project.path,versions,changed:[...changed.current.keys()],mode,run:run?experiment():null};
   if(mode==='sil'&&!(build?.adapter==='tvc-sil'&&dirty.length===0&&changed.current.size===0)){
    await prepareSil();
   }
   let result;
   try{result=await api('/ide/compile',request);}
   catch(reason){
    if(mode!=='sil'||!message(reason).includes('需要先成功编译'))throw reason;
    await prepareSil();
    result=await api('/ide/compile',request);
   }
   changed.current.clear();
   const built:Build=result.build;
   props.compiled(result,run);
   setMarkers(diagnosticLines(built.log,files));
   setStatus((result.reused?'复用编译快照':'编译成功 · '+built.seconds+' s')+' · '+built.fingerprint.slice(0,8));
   setLog([run?'测试 '+result.run.run_id:'',built.log].filter(Boolean).join('\n'));
   if(run){setRight(true);setTest(null);setView('simulation');}
  });
 }
 useEffect(()=>{
  if(!restart||activeRun||locked)return;
  const timer=setTimeout(()=>{setRestart(false);compile(true);},250);
  return ()=>clearTimeout(timer);
 },[restart,activeRun,locked,connected,rev]);
 function reloadFiles(){
  if(doing.current||debugging)return;
  doing.current=true;setTask('刷新中');props.setBusy(true);
  remember.current();setReload(v=>v+1);
 }
 function compareBuild(id:string){
  void perform('读取快照',async()=>{
   const previous=await api('/ide/snapshot',{project:project.path,file:id});
   const included=Object.keys(previous);
   const name=included.find(n=>previous[n]!==files[n]?.text&&files[n])||included.find(n=>files[n]);
   if(!name)throw new Error('快照中没有当前工程的可对比文件。');
   setSnapshot({id,files:previous});host.current?.jump({file:name});setCompare(true);
  });
 }
 function drag(e:React.PointerEvent<HTMLDivElement>){
  const box=layout.current!.getBoundingClientRect();
  e.currentTarget.setPointerCapture(e.pointerId);
  e.currentTarget.onpointermove=ev=>{
   const width=Math.min(box.width*.52,Math.max(305,box.right-ev.clientX));
   layout.current?.style.setProperty('--test-width',width+'px');
  };
  e.currentTarget.onlostpointercapture=function(){(this as HTMLDivElement).onpointermove=null;};
 }
 useEffect(()=>{
  function keydown(e:KeyboardEvent){
   if(!workspace||e.isComposing||document.querySelector('dialog[open],.modal-backdrop'))return;
   const ctrl=e.ctrlKey||e.metaKey;
   const k=e.key.toLowerCase();
   if(ctrl&&k==='s')saveFiles(e.shiftKey);
   else if(ctrl&&k==='b'&&e.shiftKey)compile(false);
   else if(ctrl&&k==='b')setSidebar(v=>!v);
   else if(ctrl&&k==='\\')setSplit(old=>old?'':active);
   else if(ctrl&&k==='j')setPanel(v=>v==='closed'?'output':'closed');
   else if(ctrl&&(k==='p'||k==='f'&&e.shiftKey)){
    setSidebar(true);host.current?.search(k==='f');
   }
   else if(k==='f9'){toggleBreakpoint(active,host.current?.position()?.lineNumber||1);}
   else if(k==='f10'&&stop)resumeDebug('next');
   else if(k==='f5'&&e.shiftKey){
    setRestart(false);
    if(debugging)debuggerSocket.current?.close();
    else if(activeRun)props.action('stop');
   }
   else if(k==='f5'&&ctrl&&activeRun&&!debugging){
    setRestart(true);props.action('stop');
   }
   else if(k==='f5'&&stop)resumeDebug('continue');
   else if(k==='f5'){if(paused)props.action('resume');else compile(true);}
   else if(e.altKey&&e.shiftKey&&k==='f')format();
   else return;
   e.preventDefault();e.stopPropagation();
  }
  window.addEventListener('keydown',keydown,true);
  return ()=>window.removeEventListener('keydown',keydown,true);
 });
 if(!workspace||!file)return <section className="ide-loading panel">{error||status}<button className="button secondary" onClick={reloadFiles}>重试</button><button className="button secondary" onClick={props.manage}>打开工程</button></section>;
 const original=snapshot?.files[active]??file.content;
 const controller=build?.fingerprint.slice(0,8);
 const testPanel=(
    <aside className="ide-test panel">
     <div className="ide-section">
      {['仿真','数据','测试','对比','回放','调试'].map((title,index)=>{
       const id=['simulation','data','tests','compare','replay','debug'][index];
       return <button key={id} aria-pressed={view===id} onClick={()=>setView(id)}>{title}</button>;
      })}
      <span className="ide-flex"/>{view!=='replay'&&<small>{number(frame?.time)} s</small>}
     </div>
     <div className="ide-test-content">
      <IdeReplay initial={replay} visible={view==='replay'} runs={runs} api={api} inspect={compareBuild}/>
      {view==='debug'&&<div className="ide-debug">
       <div className="ide-section"><strong>断点</strong><button disabled={debugging} onClick={()=>toggleBreakpoint(active,host.current?.position()?.lineNumber||1)}>切换断点 F9</button></div>
       {breaks.map(point=><div key={point.file+point.line} className="ide-bp">
        <button onClick={()=>host.current?.jump(point)}>{point.file}:{point.line}</button>
        <button disabled={debugging} onClick={()=>toggleBreakpoint(point.file,point.line)}><X size={14}/></button>
        <input disabled={debugging} placeholder="断点条件（可选）" value={point.condition}
         onChange={e=>setBreaks(old=>old.map(item=>item===point?{...item,condition:e.target.value}:item))}/>
       </div>)}
       <label>监视表达式<input disabled={debugging} placeholder="多个变量用逗号分隔" value={watch} onChange={e=>setWatch(e.target.value)}/></label>
       <div className="ide-section">
        <button aria-pressed={sampling} onClick={()=>setSampling(enabled=>!enabled)}
         title="每次命中断点后等待 200 毫秒再继续，会减慢仿真">{sampling?'停止连续采样':'连续采样'}</button>
        <small role="status">{sampling?'断点自动继续 · 200 ms':debugging?(stop?'已暂停':'运行中'):'手动断点'}</small>
       </div>
       {mode!=='quick'&&<p>源码调试需要切换至算法级仿真。</p>}
       {!debugging?<button className="button secondary" disabled={!canBuild||!breaks.length||!validDuration||mode!=='quick'} onClick={debug}><Bug size={14}/>启动源码调试</button>:
        <div className="ide-debug-actions">
         <button disabled={!stop} onClick={()=>resumeDebug('continue')}>继续 F5</button>
         <button disabled={!stop} onClick={()=>resumeDebug('next')}>单步 F10</button>
         <button disabled={!stop} onClick={()=>resumeDebug('step')}>进入</button>
         <button disabled={!stop} onClick={()=>resumeDebug('finish')}>跳出</button>
         <button disabled={!stop} onClick={()=>resumeDebug('runout')}>运行至结束</button>
         <button onClick={()=>{debuggerSocket.current?.close();setStatus('调试已停止');}}>结束调试</button>
        </div>}
       {sample&&last&&<>
        <div className="ide-section">
         <strong>{stop?'当前变量':debugging?'上次暂停快照':'调试结束 · 最后快照'}</strong>
         <small>第 {sample.count} 次{last.stack[0]&&' · '+last.stack[0].file+':'+last.stack[0].line}</small>
        </div>
        <dl className="debug-values">{Object.entries(last.watches).map(([name,value])=>{
         const before=previous?.watches[name];
         const changed=before!==undefined&&value!==before;
         return <div key={name}><dt>{name}</dt><dd className={changed?'debug-changed':''} title={changed?'上次值 '+before:undefined}>{value}</dd></div>;
        })}</dl>
        <div className="ide-section">参数与局部变量</div>
        <DebugValues values={last.locals} previous={previous?.stack[0]?.name===last.stack[0]?.name?previous?.locals:undefined}/>
        {stop&&<>
         <div className="ide-section">调用堆栈</div>
         {stop.stack.map((entry,index)=><button key={index} onClick={()=>host.current?.jump(entry)}>{entry.name} · {entry.file}:{entry.line}</button>)}
        </>}
       </>}
      </div>}
      {view==='simulation'&&<Scene frame={frame}/>}
      {(view==='simulation'||view==='data')&&<>
       <div className="ide-readings">
        <span>X 轴<b>{number(frame?.x)}°</b></span><span>Y 轴<b>{number(frame?.y)}°</b></span>
        <span>倾角<b>{number(frame?.tilt??(frame?Math.hypot(frame.x,frame.y):null))}°</b></span>
       </div>
       {view==='data'&&<div className="ide-section">
        { [['attitude','姿态'],['actuator','执行器'],['pid','PID 贡献']].map(([id,label])=>
         <button key={id} aria-pressed={chartMode===id} onClick={()=>setChartMode(id)}>{label}</button>)}
        <span className="ide-flex"/>
        <small>{recorded?recorded.length+' 帧':activeRun?'实时':''}</small>
       </div>}
       <props.Chart points={recorded??props.points} height={view==='simulation'?142:230}
        mode={view==='data'?chartMode:'attitude'}
        unit={view==='data'&&chartMode==='pid'&&frame?.control_law==='model'?'°/s²':'°'}/>
       {view==='data'&&<dl>{[
        ['估计 X',number(frame?.est_x)+'°'],['估计 Y',number(frame?.est_y)+'°'],['推力',number(frame?.thrust)+' N'],
        ['转速',number(frame?.rpm)+' rpm'],['采样数',frame?.samples],['实时倍率',number(frame?.rtf)+' ×'],
        ['角速度 °/s',frame?.gyro?.map(number).join(' / ')],['加速度 g',frame?.accel?.map(number).join(' / ')]
       ].map(([label,value])=><div key={label}><dt>{label}</dt><dd>{value??'—'}</dd></div>)}</dl>}
      </>}
      {view==='tests'&&<div className="ide-history">
       <div className="ide-section">最近测试<small>{controller}</small></div>
       {runs.length===0&&<p>暂无测试记录</p>}
       {runs.map(run=><div key={run.id}>
        <button disabled={!!busy} onClick={()=>props.report(run.id)}>{run.created_at}<small>{run.controller.slice(0,8)} · RMS {number(run.rms_tilt_deg)}°</small></button>
        <button onClick={()=>{setReplay({id:'sim:'+run.id});setView('replay');}}>回放</button>
        <button onClick={()=>void perform('读取记录',async()=>{setBaseline(await api('/runs/'+run.id));setView('compare');})}>设为基准</button>
       </div>)}
      </div>}
      {view==='compare'&&<div className="ide-comparison">
       <div className="ide-section">版本对比<button onClick={()=>setView('tests')}>选择基准</button></div>
       {baseline&&<>
        <p>{baseline.summary.created_at} · {baseline.summary.controller.slice(0,8)}</p>
        <button onClick={()=>compareBuild(baseline.run.build.id)} disabled={!!busy}><Columns2 size={15}/>对比基准源码</button>
        <dl>{[['误差 RMS',baseline.summary.rms_tilt_deg,currentTest?.summary.rms_tilt_deg],
         ['峰值误差',baseline.summary.peak_tilt_deg,currentTest?.summary.peak_tilt_deg],
         ['末态误差',baseline.summary.final_tilt_deg,currentTest?.summary.final_tilt_deg]].map(([label,prev,now])=>
          <div key={label}><dt>{label}</dt><dd>{number(prev as number)}° → {number(now as number)}°</dd></div>)}</dl>
        {currentTest&&<IdeCompare key={baseline.summary.id+testId} base={baseline} test={currentTest}/>}
       </>}
       {build&&<button disabled={!!busy} onClick={()=>compareBuild(build.id)}><FileDiff size={15}/>对比当前编译快照</button>}
      </div>}
     </div>
     {!debugging&&(view!=='replay'||activeRun)&&<div className="ide-actions">
      {frame?.summary&&!activeRun&&<button className="ide-result" title={frame.message} disabled={!!busy} onClick={()=>props.report(frame.summary!.id)}>
       {frame.status==='error'?'运行错误':frame.status==='stopped'?'已停止':frame.status==='failed'?'未稳定':frame.summary.settling_time_s===null?'未收敛':'已完成'} · RMS {number(frame.summary.rms_tilt_deg)}° <span>测试报告 ↗</span>
      </button>}
      {!!(config.target_x_deg||config.target_y_deg)&&<p className="field-note">保持目标 X {config.target_x_deg??0}° / Y {config.target_y_deg??0}° · 在实验台修改</p>}
      <div className="ide-config">
       <select aria-label="测试方案" disabled={activeRun||!!busy} value={scenario} onChange={e=>setScenario(e.target.value)}>
        <option value="current">实验台配置</option><option value="zero">零位</option>
        <option value="x">X 轴 5°</option><option value="y">Y 轴 5°</option><option value="xy">双轴 5°</option>
       </select>
       <label>时长 <input type="number" aria-label="测试时长" min={1} max={180} value={duration} disabled={activeRun||!!busy} onChange={e=>setDuration(e.target.value)}/> s</label>
       <select aria-label="运行速度" value={realtime?'real':'fast'} onChange={e=>setRealtime(e.target.value==='real')} disabled={activeRun||!!busy}>
        <option value="real">实时</option><option value="fast">全速</option>
       </select>
      </div>
      <div className="ide-run">
       <button className="button primary" disabled={activeRun?(!running&&!paused)||!connected:!canBuild||!validDuration}
        title={activeRun?'暂停或继续':'全部保存并运行仿真 F5'} onClick={()=>activeRun?props.action(paused?'resume':'pause'):compile(true)}>
        {running?<Pause size={15}/>:<Play size={15}/>}{running?'暂停':paused?'继续':activeRun?'启动中':'运行测试'}
       </button>
       <button className="button secondary" title="单步推进至下一采样帧" disabled={!paused} onClick={()=>props.action('step')}><SkipForward size={14}/>单步</button>
       <button className="button secondary" title="停止 Shift+F5" disabled={!activeRun} onClick={()=>{setRestart(false);props.action('stop');}}><Square size={13}/>停止</button>
      </div>
     </div>}
    </aside>
 );
 return <div className="flight-ide">
  <div className="ide-toolbar">
   <h1>飞控 IDE</h1>
   <button title="文件树 Ctrl+B" aria-pressed={sidebar} onClick={()=>setSidebar(!sidebar)}><PanelLeft size={16}/></button>
   <button data-project-manager title="工程管理" disabled={!!busy||debugging} onClick={()=>{if(remember.current())props.manage();}}><FolderOpen size={16}/>工程</button>
   <button title="刷新磁盘文件并保留草稿" disabled={!!busy||debugging} onClick={reloadFiles}><RefreshCw size={15}/></button>
   <i/>
   <button title="保存 Ctrl+S" disabled={!!busy||debugging||!dirty.includes(active)} onClick={()=>saveFiles(false)}><Save size={16}/>保存</button>
   <button title="全部保存 Ctrl+Shift+S" disabled={!!busy||debugging||!dirty.length} onClick={()=>saveFiles(true)}><SaveAll size={16}/>{dirty.length||''}</button>
   <button title="AStyle 格式化 Shift+Alt+F" disabled={!!busy||compare||debugging} onClick={format}><Code2 size={16}/>格式化</button>
   <button title="与磁盘版本对比" aria-pressed={compare} onClick={()=>{setSnapshot(null);setCompare(!compare);}}><FileDiff size={16}/></button>
   <button title="拆分编辑器" aria-pressed={!!split} onClick={()=>setSplit(split?'':active)}><Columns2 size={16}/></button>
   <span className="ide-flex"/>
   <select aria-label="编译范围" value={mode} disabled={!!busy||activeRun||debugging} onChange={e=>setMode(e.target.value)}>
    <option value="quick">{project.adapter==='custom'?'C++ 接口':'算法级仿真'}</option>
    {hasSketch&&<option value="sil">完整 .ino · ESP32 源码仿真</option>}
   </select>
   <button className="ide-build" title="全部保存并编译 Ctrl+Shift+B" disabled={!canBuild} onClick={()=>compile(false)}>
    {busy?<LoaderCircle className="spin" size={15}/>:<Terminal size={15}/>}{busy||'编译'}
   </button>
   <button title={popup?'停靠测试面板':'独立测试窗口'} aria-pressed={!!popup} onClick={detach}><ExternalLink size={15}/></button>
   <button title="测试面板" disabled={!!popup} aria-pressed={right} onClick={()=>setRight(!right)}><PanelRight size={16}/></button>
  </div>
  <div className={'ide-layout'+(right&&!popup?'':' no-test')} ref={layout}>
   <section className="ide-left panel">
    {file.conflict&&<div className="ide-warning"><AlertTriangle size={16}/>{active} 已被外部修改
     <button onClick={()=>{setSnapshot(null);setCompare(true);}}>查看差异</button>
     <button disabled={!!busy} onClick={()=>{file.conflict=false;update();}}>保留草稿</button>
     <button disabled={!!busy} onClick={()=>{file.conflict=false;host.current?.update(active,file.content);setCompare(false);}}>使用磁盘版</button>
    </div>}
    {compare&&<div className="ide-comparing">{snapshot? '快照 '+snapshot.id:'磁盘版本'} ↔ 当前编辑
     {snapshot&&<select aria-label="快照文件" value={active} onChange={e=>{host.current?.jump({file:e.target.value});setCompare(true);}}>
      {Object.keys(snapshot.files).filter(name=>files[name]).map(name=><option key={name} value={name}>{name}{snapshot.files[name]!==files[name].text?' •':''}</option>)}</select>}
     <button disabled={!!busy||original===file.text} onClick={()=>{host.current?.update(active,original);setCompare(false);}}>恢复到编辑器</button>
     <button onClick={()=>setCompare(false)} title="关闭对比"><X size={15}/></button>
    </div>}
    <div className="ide-body">
     <IdeEditor prefs={prefs} files={files} root={workspace.uri} positions={positions.current} host={host} active={active} tabs={tabs} dark={editorTheme==='auto'?props.dark:editorTheme==='dark'}
      sidebar={sidebar} split={split} busy={!!busy||debugging} breaks={breaks} toggleBreakpoint={toggleBreakpoint} stopped={stop?.stack[0]} compare={compare?original:undefined} onChange={update} open={open} close={close}
      markers={markers} setLanguage={setLanguage} issues={(name,items)=>setIssues(old=>({...old,[name]:items}))}/>
    </div>
    <div className={'ide-console'+(['analysis','constants','git'].includes(panel)?' ide-console-expanded':'')}>
     <div className="ide-section">
      <button aria-pressed={panel==='output'} onClick={()=>setPanel('output')}>输出</button>
      <button aria-pressed={panel==='issues'} onClick={()=>setPanel('issues')}>问题 {diagnostics.length}</button>
      <button aria-pressed={panel==='analysis'} onClick={()=>setPanel('analysis')}>固件分析</button>
      {panel==='analysis'&&<button disabled={analyzing} onClick={analyzeFirmware}>{analyzing?'分析中…':'开始分析'}</button>}
      <button aria-pressed={panel==='constants'} onClick={()=>setPanel('constants')}>常量与变量</button>
      <button aria-pressed={panel==='git'} onClick={()=>setPanel('git')}>Git</button>
      <span className="ide-flex"/>
      {panel==='output'&&log&&<input className="ide-filter" aria-label="筛选日志" placeholder="筛选日志" type="search" value={logFilter} onChange={e=>setLogFilter(e.target.value)}/>}
      <select aria-label="编辑器主题" className="ide-theme" value={editorTheme} onChange={e=>change({editorTheme:e.target.value})}>
       <option value="auto">跟随主题</option><option value="light">浅色编辑器</option><option value="dark">深色编辑器</option>
      </select>
      <small>{language}</small>
      <button title="切换输出 Ctrl+J" onClick={()=>setPanel(panel==='closed'?'output':'closed')}>{panel==='closed'?<ChevronUp size={15}/>:<ChevronDown size={15}/>}</button>
     </div>
     {panel==='output'&&<div className="ide-log" role="status">
      <b className={error?'ide-error':''}>{error||status}</b>
      {log&&<pre>{log.split('\n').filter(line=>line.toLowerCase().includes(logFilter.toLowerCase())).join('\n')}</pre>}
     </div>}
     {panel==='issues'&&<div className="ide-log">
      {diagnostics.length===0?'暂无问题':diagnostics.map((item,index)=>
       <button key={index} onClick={()=>{host.current?.jump(item);setCompare(false);}}>
        <span className={item.error?'ide-error':''}>{index<markers.length?'编译器':'clangd'} · {item.file}:{item.line}:{item.column}</span>{item.message}
       </button>)}
     </div>}
     {panel==='analysis'&&<div className="ide-log ide-analysis">
      <p>本地分析当前编辑内容（含未保存草稿）。不修改文件或上传代码。</p>
      {analysisError&&<p className="ide-error">{analysisError}</p>}
      {analysis&&<>
       <p>Cppcheck {analysis.version} · {analysis.files} 个文件 · {analysis.units} 个分析单元 · {analysis.findings.length} 条结果</p>
       <p>各 Arduino 文件单独分析；存在 ESP32 3.x 开发板包时假定主版本为 3，未模拟完整编译参数、Arduino 预处理及外部库。结果可能遗漏或误报，请结合实际编译确认。修改代码后需重新分析。</p>
       <details open><summary>潜在问题 ({analysis.findings.length})</summary>
        {analysis.findings.map((item,index)=><button key={index} onClick={()=>{host.current?.jump(item);setCompare(false);}}><span>{item.severity} · {item.file}:{item.line}</span>{item.message} [{item.id}]</button>)}
        {!analysis.findings.length&&<p>本次检查未报告问题，不代表固件没有问题。</p>}
       </details>
       <details><summary>文件依赖 ({analysis.dependencies.length})</summary>
        <IdeDependencyTree dependencies={analysis.dependencies} files={Object.keys(files)} onJump={target=>{host.current?.jump(target);setCompare(false);}}/>
       </details>
      </>}
     </div>}
     {panel==='constants'&&<IdeConstants active={active} files={files} revision={rev} readOnly={!!busy||debugging} onJump={(item,value)=>{
      setCompare(false);
      host.current?.selectSource(item.file,value?item.start:item.nameStart,value?item.value.length:item.name.length);
     }} onApply={(item,value)=>{
      const source=files[item.file];if(!source||source.text.slice(item.start,item.end)!==item.value){setError('声明位置已变化，请重新选择。');setPanel('output');return;}
      host.current?.update(item.file,source.text.slice(0,item.start)+value+source.text.slice(item.end));host.current?.selectSource(item.file,item.start,value.length);setCompare(false);
     }}/>}
     {panel==='git'&&<div className="ide-log"><IdeGit project={project.path} api={api} dirty={dirty.length}/></div>}
    </div>
   </section>
   {right&&!popup&&<div className="ide-grip" onPointerDown={drag} onDoubleClick={()=>layout.current?.style.removeProperty('--test-width')}/>}
   {right&&(popup?createPortal(testPanel,popup.document.body):testPanel)}
  </div>
 </div>;
}
