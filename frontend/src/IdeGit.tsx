import {useEffect,useState} from 'react';

type Change={file:string;index:string;worktree:string;untracked:boolean};
type Status={root:string;branch:string;changes:Change[];output?:string};
type Props={project:string;api:(path:string,body?:unknown)=>Promise<any>;dirty:number};
export default function IdeGit({project,api,dirty}:Props){
 const [status,setStatus]=useState<Status|null>(null),[busy,setBusy]=useState(false),[error,setError]=useState('');
 const [diff,setDiff]=useState(''),[title,setTitle]=useState(''),[message,setMessage]=useState('');
 async function action(name:string,extra:Record<string,unknown>={}){
  setBusy(true);setError('');
  try{
   const result=await api('/ide/git/'+name,{project,...extra});
   if(name==='diff'){setDiff(result.diff||'没有差异');setTitle(String(extra.file)+(extra.staged?' · 已暂存':' · 未暂存'));}
   else{setStatus(result);if(name==='commit'){setMessage('');setDiff(result.output||'提交完成');setTitle('提交结果');}}
  }catch(e){setError(e instanceof Error?e.message:String(e));}finally{setBusy(false);}
 }
 useEffect(()=>{void action('status');},[project]);
 const unstaged=status?.changes.filter(c=>c.untracked||c.worktree!==' ')||[];
 const staged=status?.changes.filter(c=>!c.untracked&&c.index!==' ')||[];
 function list(items:Change[],isStaged:boolean){return items.map(c=><div className="ide-git-row" key={c.file}>
  <button title="查看磁盘版本差异" onClick={()=>void action('diff',{file:c.file,staged:isStaged})}>{c.index+c.worktree} · {c.file}</button>
  <button disabled={busy} onClick={()=>void action(isStaged?'unstage':'stage',{file:c.file})}>{isStaged?'取消暂存':'暂存'}</button>
 </div>);}
 return <div className="ide-git">
  <p>Git 操作作用于所选飞控工程的仓库；差异和暂存使用磁盘文件。{dirty>0?`当前有 ${dirty} 个未保存草稿，请先保存需要纳入 Git 的更改。`:''}</p>
  <button disabled={busy} onClick={()=>void action('status')}>刷新状态</button>
  {status&&<><p>分支：{status.branch} · 仓库：{status.root}</p>
   <details open><summary>未暂存 ({unstaged.length})</summary>{list(unstaged,false)}</details>
   <details open><summary>已暂存 ({staged.length})</summary>{list(staged,true)}</details>
   <div className="ide-git-commit"><input aria-label="提交说明" placeholder="提交说明" value={message} onChange={e=>setMessage(e.target.value)}/>
    <button disabled={busy||!message.trim()||!staged.length} onClick={()=>{if(window.confirm('提交当前仓库的全部已暂存更改？'))void action('commit',{message});}}>提交已暂存更改</button></div>
  </>}
  {error&&<p className="ide-error">{error}</p>}
  {title&&<><b>{title}</b><pre>{diff}</pre></>}
 </div>;
}
