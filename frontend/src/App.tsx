import {Finder, HistoryTable, initialFilter, pages} from './Workspace';
import Settings from './Settings';
import {useAppearance} from './appearance';
import {PanelLeft,Sun,Moon,Settings2} from 'lucide-react';
import {lazy,Suspense,useEffect,useRef,useState} from 'react';
import {Activity,ArrowDownToLine,ArrowLeft,ArrowUpRight,Check,ChevronDown,Code2,Copy,Cpu,FileCode2,FolderOpen,Gauge,HelpCircle,LoaderCircle,Pause,Play,Plus,Power,RotateCcw,Rocket,SlidersHorizontal,Square,TestTube2,TriangleAlert,Wind,X,Zap} from 'lucide-react';
import {ResponsiveContainer,LineChart,Line,XAxis,YAxis,CartesianGrid,Tooltip,ReferenceLine} from 'recharts';
import Scene from './Scene';
import Parameters from './Parameters';
import Tuning from './Tuning';
import RealDevice from './RealDevice';
import CgEstimatePanel from './CgEstimatePanel';
import IdeProject from './IdeProject';
import type {TuningState} from './Tuning';
import {chartSample} from './types';
import type {Config,Frame,Project,Build,Summary,Sample} from './types';
import RecordCompare from './RecordCompare';

const ResearchLab=lazy(()=>import('./ResearchLab'));
const FlightIde=lazy(()=>import('./FlightIde'));
const statusName:Record<string,string>={ready:'就绪',starting:'准备中',running:'运行中',paused:'已暂停',completed:'已完成',failed:'未稳定',stopped:'已停止',error:'执行错误'};
const fmt=(n:unknown,d=2)=>typeof n==='number'&&Number.isFinite(n)?n.toFixed(d):'—';
async function api(path:string,body?:unknown){const r=await fetch('/api'+path,body===undefined?undefined:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});const j=await r.json();if(!r.ok)throw new Error(typeof j.detail==='string'?j.detail:JSON.stringify(j.detail));return j;}
function Chart({points,mode='attitude',height=185,unit='°'}:{points:Sample[];mode?:string;height?:number;unit?:string}){
 const last=points.at(-1);
 const targets=mode==='attitude'&&last&&(last.target_x||last.target_y)
  ? [Number(last.target_x??0),Number(last.target_y??0)] : [];
 const series=mode==='actuator'?[['azimuth','方位角','var(--accent)'],['elevation','俯仰角','var(--teal)']]:mode==='pid'?[['p','P 项','var(--accent)'],['i','I 项','var(--teal)'],['d','D 项','#9f9bd1']]:[['x','真实 X','var(--accent)'],['est_x','估计 X','var(--accent)'],['y','真实 Y','var(--teal)'],['est_y','估计 Y','var(--teal)']];
 return <div className="chart-container" style={{height}}>{points.length===0?<div className="chart-empty"><Activity size={23}/><span>暂无采样数据</span></div>:<ResponsiveContainer width="100%" height="100%"><LineChart data={points} margin={{top:12,right:16,left:-22,bottom:0}}><CartesianGrid stroke="var(--line)" strokeDasharray="3 6" vertical={false}/><XAxis dataKey="time" type="number" domain={['dataMin','dataMax']} tick={{fill:'#7f8c99',fontSize:10}} tickFormatter={v=>`${fmt(v,1)}s`} axisLine={false} tickLine={false} minTickGap={60}/><YAxis tick={{fill:'#7f8c99',fontSize:10}} tickFormatter={v=>`${fmt(v,0)}${unit}`} axisLine={false} tickLine={false} width={54}/><Tooltip contentStyle={{background:'#222b33',border:'1px solid #3c4853',borderRadius:10,fontSize:11,color:'#e5e9ed'}} labelFormatter={v=>`时间 ${fmt(v,2)} s`} formatter={(v)=>fmt(v,3)}/><ReferenceLine y={0} stroke="#55616c" strokeDasharray="3 4"/>{targets.map((angle,i)=><ReferenceLine key={i} y={angle} ifOverflow="extendDomain" stroke={i?'var(--teal)':'var(--accent)'} strokeDasharray="9 3" label={{value:(i?'Y':'X')+' 目标 '+angle+'°',position:i?'insideBottomRight':'insideTopRight',fontSize:11,fill:i?'var(--teal)':'var(--accent)'}}/>)}{series.map(([key,label,color])=><Line key={key} type="linear" dataKey={key} name={label} stroke={color} strokeWidth={key.startsWith('est')?1.2:1.8} strokeDasharray={key.startsWith('est')?'4 4':undefined} dot={false} isAnimationActive={false}/>)}</LineChart></ResponsiveContainer>}</div>;
}

export default function App(){
 const [page,setPage]=useState(location.hash==='#real'?'real':'bench'),[connected,setConnected]=useState(false),[config,setConfig]=useState<Config|null>(null),[frame,setFrame]=useState<Frame|null>(null),[project,setProject]=useState<Project|null>(null),[build,setBuild]=useState<Build|null>(null),[buildCurrent,setBuildCurrent]=useState(false),[points,setPoints]=useState<Sample[]>([]),[runs,setRuns]=useState<Summary[]>([]),[busy,setBusy]=useState(''),[notice,setNotice]=useState(''),[error,setError]=useState(''),[chartMode,setChartMode]=useState('attitude'),[showHelp,setShowHelp]=useState(false),[header,setHeader]=useState(''),[detail,setDetail]=useState<{summary:Summary;run:{config:Config;build:Build};telemetry:Frame[]}|null>(null);
 const settings=useRef<HTMLDialogElement>(null);
 const appearance=useAppearance();
 const {dark,prefs,change}=appearance;
 function toggleTheme(){
  change({theme:dark?'light':'dark'});
 }
 useEffect(()=>{
  function shortcut(event:KeyboardEvent){
   if(!(event.ctrlKey||event.metaKey)||event.key!==','||event.isComposing)return;
   if(document.querySelector('dialog[open],.modal-backdrop'))return;
   event.preventDefault();
   settings.current?.showModal();
  }
  window.addEventListener('keydown',shortcut,true);
  return ()=>window.removeEventListener('keydown',shortcut,true);
 },[]);
 const [replayRecord,setReplayRecord]=useState('');
 const [manageProject,setManageProject]=useState(false);
 const [projectSession,setProjectSession]=useState(0);
 const [ideBusy,setIdeBusy]=useState(false);
 const [collapsed,setCollapsed]=useState(()=>localStorage.getItem('studio.rail')==='compact');
 const [filter,setFilter]=useState(initialFilter);
 useEffect(()=>{window.scrollTo(0,0);},[page,detail]);
 const lastPoint=useRef(''),lastDone=useRef(''),notifyTimer=useRef<ReturnType<typeof setTimeout>|null>(null),socket=useRef<WebSocket|null>(null);
 const [neuralPolicies,setNeuralPolicies]=useState<{id:string;mode:'residual'|'residual_tapered'|'direct';controller:string;recommended:boolean;config:Partial<Config>}[]>([]);
 useEffect(()=>{if(page!=='bench')return;api('/neural-policies').then(setNeuralPolicies).catch(()=>setNeuralPolicies([]));},[page]);
 const [tuning,setTuning]=useState<TuningState>({status:'ready',history:[]});
 const [realActive,setRealActive]=useState(false);
 const [sourceRevision,setSourceRevision]=useState(0);
 const [version,setVersion]=useState(''),[bundledSil,setBundledSil]=useState(false);
 const [packagedFirmware,setPackagedFirmware]=useState<{path:string;version:string;simulation_project:string}|null>(null);
 const realFirmware=packagedFirmware&&project?.path===packagedFirmware.simulation_project?packagedFirmware:null;
 const [saved,setSaved]=useState<Config|null>(null);
 const [section,setSection]=useState('工况');
 const [custom,setCustom]=useState(false);
 const lx824=!!build?.files.some(f=>f.file.toLowerCase()==='lx824.h');
 const hasTarget=!!(config?.target_x_deg||config?.target_y_deg);
 const invalidTarget=Math.abs(config?.target_x_deg??0)>10||Math.abs(config?.target_y_deg??0)>10;
 const targetSupported=build?.adapter==='tvc-sil'&&config?.control_law==='pid'&&!config.neural_policy_id;
 const dirty=!!saved&&JSON.stringify(saved)!==JSON.stringify(config);
 const fullSil=build?.adapter==='tvc-sil';
 const tuningAlive=['starting','running','stopping'].includes(tuning.status);
 const alive=!!frame&&['running','paused','starting'].includes(frame.status);
 const locked=alive||tuningAlive;
 useEffect(()=>{let disposed=false;const poll=()=>api('/tuning/state').then(s=>{if(!disposed)setTuning(s);}).catch(()=>{});poll();const timer=setInterval(poll,1000);return()=>{disposed=true;clearInterval(timer);};},[]);
 const notify=(message:string)=>{setNotice(message);if(notifyTimer.current)clearTimeout(notifyTimer.current);notifyTimer.current=setTimeout(()=>setNotice(''),4000);};
 const [launching,setLaunching]=useState(false);
 useEffect(()=>{
  if(!launching)return;
  if(connected){
   setLaunching(false);
   notify('后台已连接');
   return;
  }
  const timer=setTimeout(()=>{
   setLaunching(false);
   setError('仍未连接到后台。请重试或双击 TVC Studio.exe。');
  },15000);
  return ()=>clearTimeout(timer);
 },[launching,connected]);
 const startBackend=async()=>{
  setError('');
  setLaunching(true);
  try{
   const response=await fetch('http://127.0.0.1:18770/start',{method:'POST',signal:AbortSignal.timeout(4000)});
   if(!response.ok)throw new Error();
  }catch{
   setLaunching(false);
   setError('本地启动服务不可用，请双击 TVC Studio.exe。');
  }
 };
 const startButton=<button className="button primary" disabled={launching} onClick={startBackend}>
  <Power size={14}/>{launching?'正在启动…':'启动后台'}
 </button>;
 const loadRuns=()=>api('/runs').then(setRuns).catch(e=>setError(String(e.message)));
 const setProjectState=(r:{project:Project;build:Build|null;build_current:boolean})=>{setProject(r.project);setBuild(r.build);
  setBuildCurrent(r.build_current);};
 const studioTitle=version?'TVC Studio '+version:'TVC Studio';
 useEffect(()=>{document.title=studioTitle;},[studioTitle]);
 useEffect(()=>{
  let disposed=false,retry:ReturnType<typeof setTimeout>;
  let initialized=false;
  const initialize=()=>api('/bootstrap').then(r=>{if(disposed)return;initialized=true;setConfig(r.config);setSaved(r.config);setFrame(r.frame);setVersion(r.version);setBundledSil(!!r.bundled_sil);setPackagedFirmware(r.packaged_firmware);setProjectState(r);setHeader(r.abi_header);loadRuns();}).catch(e=>{if(!disposed)setError(e.message);});
  let pending=initialize();
  const connect=()=>{if(disposed)return;const ws=new WebSocket(`${location.protocol==='https:'?'wss':'ws'}://${location.host}/ws`);socket.current=ws;ws.onopen=async()=>{
    if(disposed)return;
    setConnected(true);
    setError(previous=>previous==='Failed to fetch'?'':previous);
    await pending;
    if(!disposed&&!initialized)pending=initialize();
   };ws.onerror=()=>ws.close();ws.onclose=()=>{if(disposed)return;setConnected(false);retry=setTimeout(connect,1500);};
   ws.onmessage=e=>{const f:Frame=JSON.parse(e.data);setFrame(f);const key=`${f.run_id}:${f.time}`;
    if(f.time>0&&key!==lastPoint.current){if(lastPoint.current.split(':')[0]!==f.run_id)setPoints([]);lastPoint.current=key;setPoints(old=>[...old,chartSample(f)].slice(-1000));}
    if(f.summary&&lastDone.current!==f.summary.id){lastDone.current=f.summary.id;loadRuns();}
   };};connect();return()=>{disposed=true;clearTimeout(retry);socket.current?.close();};
 },[]);
 const work=async(name:string,fn:()=>Promise<void>)=>{setBusy(name);setError('');try{await fn();}catch(e){setError(e instanceof Error?e.message:String(e));}finally{setBusy('');}};
 const refreshSource=()=>work('refresh',async()=>{
  if(!project)return;
  setProjectState(await api('/project/refresh',{path:project.path}));
  setSourceRevision(v=>v+1);
  notify('已刷新工程源码');
 });
 const refreshRealSource=()=>realFirmware?work('refresh',async()=>{
  const r=await api('/bootstrap');
  setPackagedFirmware(r.packaged_firmware);setSourceRevision(v=>v+1);notify('已重新读取随包飞控源码。');
 }):refreshSource();
 const saveSettings=()=>work('save',async()=>{
  if(!config)return;
  const result=await api('/parameters/save',config);
  setSaved(result.config);
  setConfig(current=>current===config?result.config:current);
  notify('实验设置已保存');
 });
 const start=()=>work('run',async()=>{if(!config)return;await api('/simulation/start',config);setSaved(config);setPoints([]);lastPoint.current='';});
 const action=(name:string)=>work('action',async()=>{await api('/simulation/action',{action:name});if(name==='disturb')notify('已施加 0.15 N·m、持续 150 ms 的机体系扰动力矩');});
 const openRun=(id:string)=>work('detail',async()=>{const r=await api('/runs/'+id);setDetail(r);setPage('results');});
 const gainPresets=useRef<Partial<Record<Config['control_law'],Pick<Config,'kp_x'|'ki_x'|'kd_x'|'kp_y'|'ki_y'|'kd_y'|'correction_limit_deg'>>>>({});
 const switchControlLaw=(law:Config['control_law'])=>setConfig(c=>{
  if(!c||c.control_law===law)return c;
  const prior=c.control_law??'pid';
  gainPresets.current[prior]={kp_x:c.kp_x,ki_x:c.ki_x,kd_x:c.kd_x,kp_y:c.kp_y,ki_y:c.ki_y,kd_y:c.kd_y,correction_limit_deg:c.correction_limit_deg};
  const preset=gainPresets.current[law]??(law==='model'?(fullSil?{kp_x:2,ki_x:0,kd_x:2,kp_y:2,ki_y:0,kd_y:2}:{kp_x:2.56,ki_x:.05,kd_x:2,kp_y:2.56,ki_y:.05,kd_y:2}):{kp_x:.6,ki_x:0,kd_x:.03,kp_y:.6,ki_y:0,kd_y:.03});
  return {...c,...preset,control_law:law,...(fullSil&&law==='model'&&!gainPresets.current.model?{model_accel_limit_dps2:120,correction_limit_deg:15}:{})};
 });
 const setNum=(key:keyof Config,value:number)=>setConfig(c=>c?{...c,[key]:value}:c);
 const numberField=(label:string,key:keyof Config,unit:string,step=.1,min?:number,max?:number)=><label className="number-field" key={key}><span>{label}</span><div><input aria-label={label} type="number" value={config?.[key] as number??0} step={step} min={min} max={max} onChange={e=>setNum(key,Number(e.target.value))}/><small>{unit}</small></div></label>;
 const state=frame?.status||'ready';
 const engineStatus=!connected?'引擎离线':state==='completed'&&frame?.summary?.settling_time_s===null?'未收敛':statusName[state]||state;
 const scenario=custom?'custom':config?config.initial_x_deg===5&&config.initial_y_deg===0?'x':config.initial_x_deg===0&&config.initial_y_deg===5?'y':config.initial_x_deg===5&&config.initial_y_deg===5?'xy':config.initial_x_deg===0&&config.initial_y_deg===0?'zero':'custom':'x';
 function navigate(id:string){
  if(id==='settings'){settings.current?.showModal();return;}
  if(ideBusy)return;
  if(id==='project'){setManageProject(true);id='ide';}
  if(id==='ide')setReplayRecord('');
  setPage(id);
  window.scrollTo(0,0);
  if(id==='research')loadRuns();
  if(id==='results'){
   setDetail(null);
   loadRuns();
  }
 }
 return <div className={collapsed?'app-shell collapsed':'app-shell'}>
  <aside className="sidebar">
   <button className="brand" aria-label="返回仿真实验台" onClick={()=>navigate('bench')}><span className="brand-icon"><Rocket size={21} strokeWidth={1.8}/></span><span>TVC<span className="brand-studio">Studio</span></span><small>{version}</small></button>
   <Finder navigate={navigate} help={()=>setShowHelp(true)}/>
   <div className="nav-caption">导航</div>
   <nav aria-label="工作空间">{pages.map(({id,label,Icon})=>
    <button key={id} title={label} disabled={ideBusy} aria-label={label} aria-current={page===id?'page':undefined}
     className={page===id?'active':''} onClick={()=>navigate(id)}>
     <Icon size={18}/>{label}<span>{id==='ide'&&buildCurrent?<i className="tiny-dot"/>:id==='results'&&runs.length>0?runs.length:''}</span>
    </button>)}</nav>
   <div className="sidebar-bottom">
    <button title="设置 Ctrl+," aria-label="设置" onClick={()=>settings.current?.showModal()}><Settings2 size={17}/>设置<span/></button>
    <button title="接入说明" onClick={()=>setShowHelp(true)}><HelpCircle size={17}/>接入说明<ArrowUpRight size={13}/></button><div className="local-status"><span className={connected?'live-dot':'offline-dot'}/><div><b>{connected?'本地引擎在线':'本地引擎离线'}</b></div></div></div>
  </aside>
  <div className="main-shell"><header className="topbar"><div className="breadcrumb"><button className="icon-button rail-toggle" aria-expanded={!collapsed} title={collapsed?'展开侧栏':'收起侧栏'} onClick={()=>{
    localStorage.setItem('studio.rail',collapsed?'wide':'compact');
    setCollapsed(!collapsed);
   }}><PanelLeft size={17}/></button><FolderOpen size={15}/><span title={project?.path}>{project?.name||'本地工程'}</span></div><div className="topbar-right"><span className="engine-pill"><Cpu size={14}/>MuJoCo</span><span className={`state-pill ${connected?state:'offline'}`} role="status"><i/>{engineStatus}</span><button className="icon-button theme-toggle" title={dark?'切换浅色主题':'切换深色主题'} onClick={toggleTheme}>
    {dark?<Sun size={16}/>:<Moon size={16}/>}
   </button>{!connected?startButton:<button className="icon-button shutdown" title="关闭本地引擎" disabled={locked||realActive||!connected||!!busy||ideBusy} onClick={()=>{if(window.confirm('关闭本地引擎？所有工作台页面将断开连接。')) work('shutdown',async()=>{await api('/shutdown',{});notify('引擎已关闭');});}}><Power size={14}/></button>}</div></header>
   <main className={page==='ide'?'ide-main':''}>
    {page==='research'&&<Suspense fallback={<div className="panel">加载实验数据…</div>}><ResearchLab runs={runs}/></Suspense>}
    {page==='ide'&&!project&&<section className="panel ide-loading">
     <button className="button secondary" onClick={()=>setManageProject(true)}><FolderOpen size={16}/>打开工程</button>
    </section>}
    {page==='ide'&&project&&config&&<Suspense fallback={<div className="panel ide-loading">正在加载编辑器…</div>}>
     <FlightIde initialReplay={replayRecord} key={projectSession+':'+project.path} project={project} build={build} config={config} frame={frame}
      points={points} runs={runs} dark={dark} prefs={prefs} change={change} connected={connected} locked={locked||!!busy} activeRun={alive}
      api={api} Chart={Chart} action={action} manage={()=>setManageProject(true)} report={openRun} setBusy={setIdeBusy}
      saved={updated=>{setProject(updated);setBuildCurrent(false);setSourceRevision(v=>v+1);}}
      compiled={(result,started)=>{
       setProjectState(result);
       if(started){setPoints([]);lastPoint.current='';}
       if(result.build.adapter==='tvc-sil')setConfig(c=>c?{...c,use_truth:false,control_law:'pid',neural_policy_id:null}:c);
       else setConfig(c=>c?{...c,neural_policy_id:null}:c);
      }}/>
    </Suspense>}
    {page==='real'&&<RealDevice runs={runs} api={api} replay={id=>{setReplayRecord('dev:'+id);setPage('ide');}} backendConnected={connected} onActivityChange={setRealActive} projectPath={realFirmware?.path??project?.path} projectFirmware={realFirmware?.version??project?.firmware} sourceRevision={sourceRevision} onRefreshSource={refreshRealSource} refreshing={busy==='refresh'}/>}
    {page==='bench'&&<><div className="page-heading bench-heading"><div><h1>仿真实验台</h1></div><div className="heading-actions"><button className="icon-button" title="清空曲线" disabled={alive||!points.length} onClick={()=>{setPoints([]);notify('曲线已清空；下次实验从初始条件重新开始');}}><RotateCcw size={16}/></button><button className="button secondary compact" title="0.15 N·m · 持续 150 ms" disabled={!connected||state!=='running'||!!busy} onClick={()=>action('disturb')}><Zap size={14}/>施加扰动</button><button className="button secondary compact" disabled={!connected||!alive||!!busy} onClick={()=>action('stop')}><Square size={12}/>停止</button><button className="button primary" title={!connected?'等待引擎连接':!alive&&!buildCurrent?'请先在飞控 IDE 中编译':undefined} disabled={!!busy||tuningAlive||!connected||(!alive&&hasTarget&&(!targetSupported||invalidTarget))||state==='starting'||(!alive&&!buildCurrent)} onClick={()=>alive?action(state==='paused'?'resume':'pause'):start()}>{busy==='run'||state==='starting'?<LoaderCircle className="spin" size={16}/>:state==='running'?<Pause size={16}/>:<Play size={16}/>} {state==='starting'?'正在启动实验':state==='running'?'暂停实验':state==='paused'?'继续实验':dirty?'保存并开始':'开始实验'}</button></div></div>
     <div className="workbench-grid"><div className="bench-main"><div className="metric-row"><div className="metric-card"><div><Activity size={14}/><span>箭体倾角</span></div><strong>{fmt(frame?.tilt??Math.hypot(frame?.x||0,frame?.y||0))}<em>°</em></strong><p>X <b>{fmt(frame?.x)}</b><i/>Y <b>{fmt(frame?.y)}</b></p></div><div className="metric-card"><div><Wind size={14}/><span>当前推力</span></div><strong>{fmt(frame?.thrust)}<em>N</em></strong><p>{frame?.rpm!==undefined&&<>转速 <b>{fmt(frame.rpm,0)} RPM</b><i/></>}油门 <b>{fmt(frame?.throttle,0)}%</b><span className="mini-meter"><i style={{width:`${frame?.throttle||0}%`}}/></span></p></div><div className="metric-card"><div><Gauge size={14}/><span>实验时间</span></div><strong>{fmt(frame?.time)}<em>s</em></strong><p>设定时长 <b>{config?.duration_s??'—'} s</b></p></div></div>
      {state!=='starting'&&!!(frame?.target_x||frame?.target_y)&&<div className="tracking-line">
       <span>保持目标　X {fmt(frame?.target_x)}°　Y {fmt(frame?.target_y)}°</span>
       <strong>跟踪误差 {fmt(frame?.target_error_tilt)}°</strong>
      </div>}
      <section className="viewport panel"><Scene frame={frame} interactive={connected}/>{frame?.message&&['starting','failed','error','completed','stopped'].includes(state)&&<div className={`run-message ${state==='completed'&&frame?.summary&&frame.summary.settling_time_s===null?'failed':state}`}><span>{state==='completed'&&frame?.summary?.settling_time_s!==null?<Check size={15}/>:<TriangleAlert size={15}/>} {state==='completed'&&frame.summary&&frame.summary.settling_time_s===null?'实验结束，姿态未持续保持在目标 ±2° 内。':frame.message}</span>{frame.run_id&&state!=='starting'&&<button onClick={()=>openRun(frame.run_id!)}>查看报告<ArrowUpRight size={13}/></button>}</div>}</section>
      <section className="telemetry panel"><div className="panel-heading"><div className="tabs">{[['attitude','姿态响应'],['actuator','执行器'],['pid','PID 贡献']].map(([id,label])=><button key={id} className={chartMode===id?'active':''} onClick={()=>setChartMode(id)}>{label}</button>)}</div><div className="chart-legend"><span><i className="legend-x"/>{chartMode==='actuator'?'方位角':chartMode==='pid'?'X 轴':'X 方向'}</span>{chartMode!=='pid'&&<span><i className="legend-y"/>{chartMode==='actuator'?'俯仰偏转':'Y 方向'}</span>}{chartMode==='attitude'&&<small>虚线为估计值</small>}</div></div><Chart points={points} mode={chartMode} unit={chartMode==='pid'&&(frame?.control_law??config?.control_law)==='model'?'°/s²':'°'}/></section>
     </div><aside className="inspector"><section className="controller-card panel"><div className="card-label"><Code2 size={15}/>控制器<button title="打开飞控 IDE" onClick={()=>navigate('ide')}><ArrowUpRight size={16}/></button></div><h3 title={build?.scope||project?.scope}>{project?.firmware||project?.name||'尚未读取工程'}</h3><div className="build-line"><span className={buildCurrent?'success-text':'muted'}><i className={buildCurrent?'tiny-dot':'offline-dot'}/>{buildCurrent?(fullSil?'完整 .ino · 源码仿真':build?.adapter==='tvc'?'算法级仿真':'C++ 编译就绪'):'待编译'}</span>{build&&<code>{build.fingerprint.slice(0,8)}</code>}{!buildCurrent&&<button className="project-link" onClick={()=>navigate('project')}>打开工程<ArrowUpRight size={14}/></button>}</div></section>
      <section className="experiment-panel panel cg-live-panel"><CgEstimatePanel compact online={connected} fresh={connected&&state==='running'} estimate={frame?.cg_estimate}/></section>
       <section className="experiment-panel panel bench-settings">
        <div className="card-label"><SlidersHorizontal size={15}/>实验设置<button title="打开模型参数" onClick={()=>setPage('parameters')}><ArrowUpRight size={16}/></button></div>
        <div className="save-row">
         <span role="status" className={dirty?'draft':''}>{busy==='save'?'保存中…':dirty?'未保存':saved?'已保存':'读取中…'}</span>
         <button className="text-button" disabled={!dirty||locked||!!busy} onClick={()=>{setConfig(saved);setCustom(false);gainPresets.current={};}}>还原</button>
         <button className="button secondary compact" disabled={!dirty||locked||!!busy||!connected||invalidTarget} onClick={saveSettings}>保存设置</button>
        </div>
        <div className="setting-nav">{['工况','控制','高级'].map(name=><button key={name} aria-pressed={section===name} onClick={()=>setSection(name)}>{name}</button>)}</div>
        <fieldset disabled={locked||!config||!!busy}>
         <div hidden={section!=='工况'}>
          {(targetSupported||hasTarget)&&<div className="target-setting">
           <div className="target-heading"><strong>保持目标倾角</strong><button className="text-button" disabled={!hasTarget} onClick={()=>setConfig(c=>c?{...c,target_x_deg:0,target_y_deg:0}:c)}>回到竖直</button></div>
           <div className="field-grid">{numberField('X 目标角','target_x_deg','°',.1,-10,10)}{numberField('Y 目标角','target_y_deg','°',.1,-10,10)}</div>
           <p className="field-note" role="status">{invalidTarget?'目标超出范围，请输入 −10° 到 +10°。':!targetSupported?'请使用完整固件 SIL 角度 PID，或将目标归零。':hasTarget?'持续跟踪目标，归零后可切换控制律和策略。':'每轴 ±10°，双轴为零时竖直回正。'}</p>
          </div>}
<label className="select-field"><span>初始场景</span><div><select value={scenario} onChange={e=>{setCustom(e.target.value==="custom");const values:Record<string,number[]>={x:[5,0],y:[0,5],xy:[5,5],zero:[0,0]};if(values[e.target.value])setConfig(c=>c?{...c,initial_x_deg:values[e.target.value][0],initial_y_deg:values[e.target.value][1]}:c);}}><option value="x">X 向初始偏转</option><option value="y">Y 向初始偏转</option><option value="xy">双轴初始偏转</option><option value="zero">竖直静置</option><option value="custom">自定义偏转</option></select><ChevronDown size={14}/></div></label><div className="field-grid">{numberField('X 轴初始角','initial_x_deg','°',1,-30,30)}{numberField('Y 轴初始角','initial_y_deg','°',1,-30,30)}</div>{numberField('实验时长','duration_s','s',1,1,180)}{fullSil?<p className="field-note">{lx824?'LX-824 · 俯仰中位 120°（逻辑角 135°）':'方位中位 180° · 俯仰中位 135°'}</p>:<div className="field-grid">{numberField('初始方位角','initial_azimuth_deg','°',1,0,360)}{numberField('初始俯仰角','initial_elevation_deg','°',1,85,185)}</div>}
       {fullSil&&<><label className="select-field"><span>油门控制</span><div><select value={config?.throttle_mode??'fixed'} onChange={e=>setConfig(c=>c?{...c,throttle_mode:e.target.value as Config['throttle_mode']}:c)}><option value="fixed">固定油门</option><option value="tilt_rate">倾角 + 角速度自动油门</option></select><ChevronDown size={14}/></div></label>{config?.throttle_mode==='tilt_rate'&&<><div className="field-grid">{numberField('倾角增益','throttle_tilt_gain','%/°',.01,0,5)}{numberField('角速度增益','throttle_rate_gain','%/(°/s)',.01,0,5)}{numberField('自动油门上限','throttle_max_pct','%',1,1,100)}{numberField('倾角死区','throttle_deadband_deg','°',1,0,30)}{numberField('油门变化速度','throttle_ramp_pct_s','%/s',1,1,100)}</div><p className="field-note">自动油门依据倾角和横向角速度计算。</p></>}</>}
       <label className="slider-field"><span>基准油门<b>{fmt(config?.throttle_pct,0)}<small>%</small></b></span><input aria-label="基准油门" type="range" min="0" max="100" value={config?.throttle_pct??0} onChange={e=>setNum('throttle_pct',Number(e.target.value))}/><div><small>0%</small><small>100%</small></div></label>

         </div>
         <div hidden={section!=='控制'}>
<><label className="select-field"><span>飞控控制律</span><div><select aria-label="飞控控制律" value={config?.control_law??'pid'} onChange={e=>switchControlLaw(e.target.value as Config['control_law'])}><option value="pid">角度 PID</option><option value="model" disabled={hasTarget}>模型换算（实验）</option></select></div></label>{config?.control_law==='model'&&<details className="context-help"><summary>模型换算说明</summary><p className="field-note">由当前模型估计重力配平与两轴控制效能，将 PID 的期望角加速度换算成推力纠偏方向，再解算舵角。P/I/D 的输出单位为 °/s²；目标角加速度上限可调整，舵机行程和限速仍单独限制。切换时自动载入本模式的起始增益，本页面切回时恢复之前编辑的增益。模型尚未实物标定。<button className="text-button" onClick={()=>setConfig(c=>c?{...c,kp_x:2.56,ki_x:.05,kd_x:2,kp_y:2.56,ki_y:.05,kd_y:2}:c)}>载入模型模式起始增益</button></p></details>}{config?.control_law==='model'&&(config.model_accel_limit_dps2===undefined?<p className="field-note">当前引擎尚未加载新的加速度上限设置；等待当前训练结束后重启引擎即可更新。</p>:numberField('目标角加速度上限','model_accel_limit_dps2','°/s²',1,3,300))}{fullSil&&config?.control_law==='pid'&&<CompensationEditor config={config} setConfig={setConfig} lx824={lx824}/>}<div className="section-title">控制增益</div><div className="gain-grid"><span/><small>P</small><small>I</small><small>D</small>{(['x','y'] as const).map(axis=><ReactGain key={axis} axis={axis} config={config} setNum={setNum}/>)}</div><div className="field-grid">{numberField('最大修正','correction_limit_deg','°',1,1,50)}{!fullSil&&numberField('指令限速','slew_us','µs/次',1,1,100)}</div>{fullSil&&config?.control_law==='pid'&&<div className="field-grid">{numberField('X 配平偏转','trim_x_deg','°',.1,-25,25)}{numberField('Y 配平偏转','trim_y_deg','°',.1,-25,25)}</div>}</>
         </div>
         <div hidden={section!=='高级'}>
       <label className="select-field"><span>神经网络策略（仿真）</span><div><select aria-label="神经网络策略（仿真）" disabled={!fullSil||!buildCurrent||hasTarget} value={config?.neural_policy_id??''} onChange={e=>{const selected=neuralPolicies.find(p=>p.id===e.target.value);setConfig(c=>c?{...c,...selected?.config,neural_policy_id:selected?.id??null}:c);}}><option value="">PID 基线</option>{neuralPolicies.filter(p=>p.controller===build?.fingerprint).map(p=><option key={p.id} value={p.id}>{p.mode==='direct'?'纯网络':p.mode==='residual_tapered'?'PID＋网络补偿（近零渐退）':'PID＋网络补偿'} · {p.id}{p.recommended?'':'（实验）'}</option>)}</select></div>{config?.neural_policy_id&&<small>已载入训练时的控制参数和物理配置。</small>}{(!fullSil||!buildCurrent)&&<small>在飞控 IDE 中接入完整飞控 SIL 后可选择策略。</small>}{fullSil&&buildCurrent&&!neuralPolicies.some(p=>p.controller===build?.fingerprint)&&<small>当前内核没有匹配的策略。</small>}</label>
       {bundledSil&&(!fullSil||!buildCurrent||!neuralPolicies.some(p=>p.controller===build?.fingerprint))&&<button className="button secondary" type="button" disabled={!!busy} onClick={()=>work('build',async()=>{setProjectState(await api('/project/use-bundled-sil',{}));setConfig(c=>c?{...c,use_truth:false,neural_policy_id:null}:c);})}>使用随包仿真内核</button>}
       <details><summary>推进器与舵机<ChevronDown size={13}/></summary><div className="details-fields">{config?.thrust_mode==='rpm_curve'?<p className="field-note">转速曲线模式<button className="text-button" onClick={()=>setPage('parameters')}>调整曲线</button></p>:numberField('满油门推力','max_thrust_n','N',.5,0,100)}<div className="field-grid">{numberField('电机响应','motor_tau_s','s',.01,.005,2)}{numberField('舵机响应','servo_tau_s','s',.01,.005,1)}{numberField('舵机扭矩上限','servo_torque_nm','N·m',.1,.01,10)}{numberField('舵机速度上限','servo_speed_deg_s','°/s',10,1,720)}</div>{numberField('仿真方位微调','azimuth_trim_deg','°',1,-180,180)}<p className="field-note">响应与扭矩待标定</p></div></details>
       <details><summary>传感器与物理参数<ChevronDown size={13}/></summary><div className="details-fields"><label className="check-field"><input type="checkbox" disabled={fullSil} checked={!fullSil&&(config?.use_truth??false)} onChange={e=>setConfig(c=>c?{...c,use_truth:e.target.checked}:c)}/>直接使用真实姿态<small>用于隔离估计误差</small></label><div className="field-grid">{numberField('陀螺仪噪声','gyro_noise_dps','°/s',.01,0,5)}{numberField('加速度噪声','accel_noise_g','g',.001,0,.2)}{numberField('测量延迟','latency_ms','ms',1,0,300)}{numberField('丢帧概率','drop_pct','%',1,0,80)}{numberField('质量倍率','mass_scale','×',.1,.1,5)}{numberField('重心轴向偏移','cg_offset_mm','mm',1,-100,100)}{numberField('轴承阻尼','bearing_damping','Nms',.001,0,1)}{numberField('IMU 距支点','imu_height_mm','mm',5,-200,200)}</div>{numberField('随机种子','seed','',1,0,2147483647)}<label className="check-field"><input type="checkbox" checked={config?.realtime??true} onChange={e=>setConfig(c=>c?{...c,realtime:e.target.checked}:c)}/>按实际时间运行</label></div></details>

         </div>
      </fieldset></section>


     </aside></div>
    </>}
    {page==='parameters'&&config&&<Parameters config={config} onChange={setConfig} disabled={locked} onBack={()=>setPage('bench')} onSaved={()=>{setSaved(config);notify('模型参数已保存，将用于下一次实验');}}/>}
    {page==='tuning'&&config&&<Tuning config={config} fullSil={fullSil} state={tuning} disabled={alive} available={connected&&buildCurrent&&['tvc','tvc-sil'].includes(build?.adapter||'')} onState={setTuning} onApplied={(c,message)=>{setConfig(c);setSaved(c);setPage('bench');notify(message||'候选 PID 已保存至仿真配置，可开始实验观察');}}/>}
    {page==='results'&&<><div className="page-heading"><div><h1>{detail?'实验报告':'测试记录'}</h1>{detail&&<p>{detail.summary.id}</p>}</div><div className="heading-actions">{detail?<><button className="button secondary" onClick={()=>setDetail(null)}><ArrowLeft size={15}/>全部记录</button><a className="button primary" href={`/api/runs/${detail.summary.id}/csv`}><ArrowDownToLine size={15}/>导出 CSV</a></>:<>{runs.length>=2&&<button className="button secondary" onClick={()=>document.getElementById('record-comparison')?.scrollIntoView({block:'start'})}>对比记录</button>}<button className="button secondary" onClick={()=>setPage('bench')}><Plus size={15}/>开始新实验</button></>}</div></div>
     {detail?<><div className="report-banner"><span className={`state-pill ${detail.summary.status}`}><i/>{statusName[detail.summary.status]}</span><p>{detail.summary.message}</p><code>{detail.summary.controller.slice(0,12)}</code></div><div className="report-metrics">{[['峰值误差',detail.summary.peak_tilt_deg,'°'],['误差 RMS',detail.summary.rms_tilt_deg,'°'],['末态误差',detail.summary.final_tilt_deg,'°'],['进入 ±2° 并保持',detail.summary.settling_time_s,'s'],['输出受限占比',detail.summary.limited_pct,'%']].map(([name,value,unit])=><div className="metric-card" key={name as string}><span>{name as string}</span><strong>{fmt(value)}<em>{unit as string}</em></strong></div>)}</div><section className="panel report-chart"><div className="panel-heading"><h3>完整姿态响应{detail.summary.target_active&&<> · 目标 X {detail.summary.target_x_deg}° / Y {detail.summary.target_y_deg}°</>}</h3><small>{detail.summary.sample_count} 个采样点</small></div><Chart points={detail.telemetry} height={300}/></section><CgEstimatePanel fresh estimate={detail.telemetry.at(-1)?.cg_estimate??{available:false,reason:'该记录没有重心估计字段（旧记录或估算器未接入）'}}/><div className="report-bottom"><section className="panel"><h3>实验条件</h3><dl><dt>目标倾角 X / Y</dt><dd>{detail.run.config.target_x_deg??0}° / {detail.run.config.target_y_deg??0}°</dd><dt>初始机体倾角</dt><dd>{detail.run.config.initial_x_deg}° / {detail.run.config.initial_y_deg}°</dd>{detail.summary.preparation?.release_servo_deg&&<><dt>启动阶段 / 实验起始舵角</dt><dd>{fmt(detail.summary.preparation.duration_s)} s · {fmt(detail.summary.preparation.release_servo_deg[0])}° / {fmt(detail.summary.preparation.release_servo_deg[1])}°</dd></>}<dt>飞控控制律</dt><dd>{detail.run.config.control_law==='model'?'模型换算（实验）':'角度 PID'}</dd>{detail.run.config.control_law==='model'&&<><dt>目标角加速度上限</dt><dd>{fmt(detail.run.config.model_accel_limit_dps2??15)} °/s²</dd></>}<dt>重心偏移补偿回正</dt><dd>{detail.run.config.cg_compensation_enabled?'开启':'关闭'}</dd>{detail.run.config.cg_compensation_enabled&&<><dt>补偿参数（增益 / 上限 / 死区）</dt><dd>{detail.run.config.cg_comp_gain} 1/s / {detail.run.config.cg_comp_limit_deg}° / {detail.run.config.cg_comp_deadband_deg}°</dd><dt>补偿泄漏 / 限速</dt><dd>{detail.run.config.cg_comp_leak_per_s} 1/s / {detail.run.config.cg_comp_rate_limit_dps} °/s</dd></>}<dt>X / Y 配平偏转</dt><dd>{detail.run.config.trim_x_deg??0}° / {detail.run.config.trim_y_deg??0}°</dd><dt>X 向 P / I / D</dt><dd>{detail.run.config.kp_x} / {detail.run.config.ki_x} / {detail.run.config.kd_x}</dd><dt>Y 向 P / I / D</dt><dd>{detail.run.config.kp_y} / {detail.run.config.ki_y} / {detail.run.config.kd_y}</dd><dt>最大推力 / 基准油门</dt><dd>{detail.run.config.max_thrust_n} N / {detail.run.config.throttle_pct}%</dd><dt>测量延迟 / 丢帧</dt><dd>{detail.run.config.latency_ms} ms / {detail.run.config.drop_pct}%</dd><dt>姿态输入</dt><dd>{detail.run.build.adapter==='custom'?'由自定义 C++ 控制器决定':detail.run.config.use_truth?'真实姿态':'原始 IMU 与 C++ 姿态估计'}</dd><dt>随机种子</dt><dd>{detail.summary.seed}</dd></dl></section><section className="panel"><h3>控制器溯源</h3><p>{detail.summary.scope}</p><code className="fingerprint">{detail.summary.controller}</code><div className="snapshot-files">{detail.run.build.files.map(f=><div key={f.file}><FileCode2 size={13}/><span>{f.file}</span><code>{f.sha256.slice(0,8)}</code></div>)}</div><p className="field-note">仿真记录 · 硬件参数为估算值</p></section></div></>:<section className="runs-table panel">{runs.length===0?<div className="empty-state"><TestTube2 size={36} strokeWidth={1}/><h3>暂无测试记录</h3><button className="button primary" onClick={()=>setPage('bench')}><Play size={14}/>前往实验台</button></div>:<HistoryTable runs={runs} filter={filter} change={setFilter} open={openRun} statusName={statusName} fmt={fmt}/> }</section>}{runs.length>1&&<PairCompare runs={runs}/>}
    </>}
   </main><footer className="statusbar"><span><i className={connected?'tiny-dot':'offline-dot'}/>{connected?'引擎已连接':'连接中断'}<i className="separator"/><span>物理 1000 Hz · 控制 100 Hz · IMU 200 Hz</span></span><span>{frame&&frame.time>0&&<>样本年龄 {fmt(frame.age_ms,1)} ms <i className="separator"/>实时倍率 {fmt(frame.rtf,2)}×<i className="separator"/></>}TVC Studio {version}</span></footer>
  </div>
  {manageProject&&<IdeProject project={project} build={build} current={buildCurrent} revision={sourceRevision}
   locked={locked||!!busy||ideBusy} api={api} close={()=>setManageProject(false)}
   help={()=>{setManageProject(false);setShowHelp(true);}}
   select={result=>{
    setProjectState(result);
    setReplayRecord('');
    setProjectSession(n=>n+1);
    setSourceRevision(n=>n+1);
    setManageProject(false);
    notify('已打开工程 · '+result.project.name);
   }}/>}
  <Settings dialog={settings} {...appearance}/>
  {notice&&<div className="toast" role="status"><Check size={16}/>{notice}</div>}
  {error&&<div className="modal-backdrop" onClick={()=>setError('')}><section className="dialog error-dialog" onClick={e=>e.stopPropagation()}><div className="dialog-heading"><h3><TriangleAlert size={19}/>操作未完成</h3><button onClick={()=>setError('')}><X size={18}/></button></div><pre>{error==='Failed to fetch'&&!connected?'无法连接本地后台。':error}</pre>
   {!connected&&startButton} <button className="button secondary" onClick={()=>setError('')}>返回工作台</button></section></div>}
  {showHelp&&<div className="modal-backdrop" onClick={()=>setShowHelp(false)}><section className="dialog help-dialog" onClick={e=>e.stopPropagation()}><div className="dialog-heading"><div><h2>控制器接入</h2></div><button onClick={()=>setShowHelp(false)}><X size={19}/></button></div><div className="help-steps"><div><b>01</b><p><strong>读取本地工程</strong>当前 TVC 工程直接编译原始 Attitude、HistoryAttitude 和 GimbalPid 头文件，原工程保持不变。</p></div><div><b>02</b><p><strong>其他飞控使用明确接口</strong>在工程根目录放置 sim_controller.cpp，实现下方四个函数。sim_sample 以 200 Hz 收到机体系 IMU，sim_step 以 100 Hz 输出 PWM 与油门。</p></div><div><b>03</b><p><strong>编译，再开始实验</strong>每次编译固定源码快照并生成指纹。源码变化后需重新编译；每次测试在独立进程中运行。</p></div></div><div className="api-heading"><span>sim_api.h · 接口 v1</span><button onClick={()=>{navigator.clipboard.writeText(header).then(()=>notify('接口定义已复制')).catch(()=>notify('复制失败，请选中接口定义手动复制'));}}><Copy size={14}/>复制</button></div><pre className="api-code">{header}</pre><p className="field-note">IMU 为机体系比力（g）与角速度（°/s）。理想 IMU 默认位于支点，位置可在参数中调整；尚未模拟 MPU6050 寄存器、网络和外设时序。提供真值输入用于基线控制器，原工程默认使用自身姿态估计。</p></section></div>}
 </div>;
}
function ReactGain({axis,config,setNum}:{axis:'x'|'y';config:Config|null;setNum:(k:keyof Config,v:number)=>void}){return <><label>{axis.toUpperCase()}</label>{(['kp','ki','kd'] as const).map(g=>{const key=`${g}_${axis}` as keyof Config;return <input aria-label={`${axis.toUpperCase()} 轴 ${g.toUpperCase()}`} key={key} type="number" min="0" max={g==='kp'?10:2} step={g==='kp'?.1:.01} value={config?.[key] as number??0} onChange={e=>setNum(key,Number(e.target.value))}/>;})}</>;}


const COMPENSATION_DEFAULTS={cg_comp_gain:.2,cg_comp_limit_deg:4,cg_comp_deadband_deg:.8,cg_comp_leak_per_s:.05,cg_comp_rate_limit_dps:.5};
const BASELINE_GAINS={control_law:'pid' as const,kp_x:.15,ki_x:.25,kd_x:.1,kp_y:.15,ki_y:.25,kd_y:.1,correction_limit_deg:9,trim_x_deg:-6,trim_y_deg:4};
const DAMPING_PRESETS={
 lx824:{kp_x:.35,ki_x:.4,kd_x:.22,kp_y:.35,ki_y:.4,kd_y:.22,trim_x_deg:-12,trim_y_deg:7,correction_limit_deg:18},
 pwm:{kp_x:.25,ki_x:.25,kd_x:.2,kp_y:.25,ki_y:.25,kd_y:.2,trim_x_deg:-7,trim_y_deg:4,correction_limit_deg:11}
};
// 9°/12° 为旧 PWM 的历史 SIL 对比限幅，界面仍可手动改任意 1～50°。

function CompensationEditor({config,setConfig,lx824}:{config:Config;setConfig:React.Dispatch<React.SetStateAction<Config|null>>;lx824:boolean}){
 const [undo,setUndo]=useState<{prior:Partial<Config>,patch:Partial<Config>}|null>(null);
 const [limitPreset,setLimitPreset]=useState(9);
 const damping=DAMPING_PRESETS[lx824?'lx824':'pwm'];
 const dampingName=lx824?'LX-824':'旧 PWM';
 const matched=Object.entries(damping).every(([key,value])=>config[key as keyof Config]===value);
 const applyPreset=(patch:Partial<Config>)=>{
  const prior=Object.fromEntries(Object.keys(patch).map(key=>[key,config[key as keyof Config]]));
  setUndo({prior,patch});
  setConfig(c=>c?{...c,...patch}:c);
 };
 const apply=(enabled:boolean)=>applyPreset({...BASELINE_GAINS,correction_limit_deg:limitPreset,...COMPENSATION_DEFAULTS,cg_compensation_enabled:enabled});
 const restore=()=>{
  if(!undo)return;
  const prior=Object.fromEntries(Object.entries(undo.prior).filter(([key])=>config[key as keyof Config]===undo.patch[key as keyof Config]));
  setConfig(c=>c?{...c,...prior}:c);
  setUndo(null);
 };
 const field=(label:string,key:keyof Config,unit:string,step:number,min:number,max:number)=><label className="number-field" key={key}><span>{label}</span><div><input aria-label={label} type="number" step={step} min={min} max={max} value={config[key] as number} onChange={e=>setConfig(c=>c?{...c,[key]:Number(e.target.value)}:c)}/><small>{unit}</small></div></label>;
 return <div className="compensation-editor">
  <div className="preset-row">
   <button type="button" className="text-button" disabled={matched||!!config.neural_policy_id} onClick={()=>applyPreset(damping)}>{matched?dampingName+' 抑振参数已匹配':'载入 '+dampingName+' 抑振参数'}</button>
   {undo&&<button type="button" className="text-button" onClick={restore}>撤销预设</button>}
  </div>
  {config.neural_policy_id&&<p className="field-note">在高级设置中切回 PID 基线后可载入预设。</p>}
  <label className="check-field"><input aria-label="启用重心偏移补偿" type="checkbox" checked={config.cg_compensation_enabled} onChange={e=>setConfig(c=>c?{...c,cg_compensation_enabled:e.target.checked}:c)}/> 重心偏移补偿回正</label>
  {config.cg_compensation_enabled&&<details><summary>补偿参数<ChevronDown size={13}/></summary><div className="field-grid">{field('补偿学习增益','cg_comp_gain','1/s',.01,.01,10)}{field('补偿幅值上限','cg_comp_limit_deg','°',.1,.1,15)}{field('补偿死区','cg_comp_deadband_deg','°',.1,0,15)}{field('补偿变化限速','cg_comp_rate_limit_dps','°/s',.01,.01,10)}{field('补偿泄漏','cg_comp_leak_per_s','1/s',.01,0,10)}</div>
   <p className="field-note">估计与现有 X/Y 配平同坐标，仅对普通单环 PID 生效；不读取配重舵机或仿真真值。</p></details>}
  <details><summary>旧 PWM 历史对比<ChevronDown size={13}/></summary>
  <label className="select-field"><span>旧 PWM 历史对比限幅</span><div><select aria-label="补偿对比限幅预设" value={limitPreset} onChange={e=>setLimitPreset(Number(e.target.value))}><option value={9}>9° · 旧 PWM 历史基线（负向饱和）</option><option value={12}>12° · 旧 PWM 历史对比（负向/动态净收益）</option></select><ChevronDown size={14}/></div></label>
  <div className="compensation-presets">
   <button type="button" className="text-button" disabled={!!config.neural_policy_id} onClick={()=>apply(false)}>载入普通 PID 基准</button>
   <button type="button" className="text-button" disabled={!!config.neural_policy_id} onClick={()=>apply(true)}>载入补偿组</button>
  </div></details>
 </div>;
}

function PairCompare({runs}:{runs:Summary[]}){
 return <RecordCompare runs={runs}/>;
}
