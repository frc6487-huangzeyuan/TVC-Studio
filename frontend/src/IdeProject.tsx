import {useEffect,useRef,useState} from 'react';
import {FolderOpen,Plus,RefreshCw,X} from 'lucide-react';
import FirmwareBuild from './FirmwareBuild';
import type {Build,Project} from './types';

type Selection={project:Project;build:Build|null;build_current:boolean};
type Props={
 project:Project|null;build:Build|null;current:boolean;locked:boolean;revision:number;
 api:(path:string,body?:unknown)=>Promise<any>;
 close:()=>void;help:()=>void;select:(result:Selection)=>void;
};

export default function IdeProject({project,build,current,locked,revision,api,close,help,select}:Props){
 const dialog=useRef<HTMLDialogElement>(null);
 const [path,setPath]=useState(project?.path??'');
 const [busy,setBusy]=useState(false);
 const [error,setError]=useState('');
 const [firmware,setFirmware]=useState(false);
 const [template,setTemplate]=useState<string>();
 useEffect(()=>{
  const element=dialog.current!;
  element.showModal();
  return ()=>element.close();
 },[]);
 async function open(action:'browse'|'scan'|'refresh'|'custom'|'create'){
  if(locked||busy)return;
  setError('');
  setBusy(true);
  try{
   const state=await api('/firmware/build');
   if(state.status==='running')throw new Error('固件编译中，请等待编译结束。');

   let folder=path.trim();
   if(action==='browse'){
    const picked=await api('/project/choose-folder',{path:folder});
    if(!picked.path)return;
    folder=picked.path;
    setPath(folder);
   }
   if(action==='refresh')folder=project!.path;
   if(action==='custom'||action==='create'){
    const {root}=await api('/bootstrap');
    folder=root.replace(/\\/g,'/')+'/controllers/custom';
    try{
     select(await api('/project/scan',{path:folder}));
    }catch(e){
     if(!(e instanceof Error)||!e.message.includes('工程目录不存在'))throw e;
     if(action==='create')select(await api('/adapter/save',{content:template}));
     else setTemplate((await api('/adapter/template')).content);
    }
    return;
   }
   select(await api(action==='refresh'?'/project/refresh':'/project/scan',{path:folder}));
  }catch(e){
   setError(e instanceof Error?e.message:String(e));
  }finally{setBusy(false);}
 }
 return <dialog ref={dialog} className="ide-project" aria-label="工程管理" onCancel={event=>{
  event.preventDefault();
  if(!busy)close();
 }}>
  <header>
   <h2>工程管理</h2>
   <button className="icon-button" aria-label="关闭工程管理" onClick={close} disabled={busy}><X size={17}/></button>
  </header>
  <div className="project-tabs" role="group" aria-label="工程选项">
   <button aria-pressed={!firmware} disabled={busy} onClick={()=>setFirmware(false)}>本地工程</button>
   <button aria-pressed={firmware} disabled={busy||!project} onClick={()=>setFirmware(true)}>ESP32 固件</button>
  </div>
  {firmware?<FirmwareBuild projectPath={project?.path} revision={revision}/>:<>
   {project&&<section className="project-summary">
    <strong title={project.path}>{project.name}</strong>
    <span>{project.file_count} 个源文件{project.firmware&&' · '+project.firmware}</span>
    <p>{current&&build?build.scope:project.scope}</p>
    <small>{current&&build?'已编译 · '+build.fingerprint.slice(0,12)+' · '+build.seconds+' s':'待编译'}</small>
   </section>}
   <form onSubmit={event=>{event.preventDefault();void open('scan');}}>
    <label htmlFor="project-path">工程目录</label>
    <input id="project-path" aria-label="飞控工程路径" value={path} disabled={busy||locked} onChange={e=>setPath(e.target.value)} placeholder="输入工程文件夹路径"/>
    <div className="project-actions">
     <button type="button" className="button secondary" disabled={busy||locked} onClick={()=>open('browse')}><FolderOpen size={15}/>选择文件夹</button>
     <button type="button" className="button secondary" disabled={!project||busy||locked} onClick={()=>open('refresh')}><RefreshCw size={14}/>刷新当前工程</button>
     <button className="button primary" disabled={busy||locked||!path.trim()}>读取工程</button>
    </div>
   </form>
   {error&&<p role="alert" className="tuning-inline-error">{error}</p>}
   <footer className="project-actions">
    <button className="button secondary" disabled={locked||busy} onClick={()=>open('custom')}><Plus size={15}/>自定义控制器</button>
    <button className="text-button" disabled={busy} onClick={help}>查看接口定义</button>
   </footer>
   {template!==undefined&&<div className="project-template">
    <pre>{template}</pre>
    <button className="button primary" disabled={busy||locked} onClick={()=>open('create')}>创建并编辑 sim_controller.cpp</button>
   </div>}
  </>}
 </dialog>;
}
