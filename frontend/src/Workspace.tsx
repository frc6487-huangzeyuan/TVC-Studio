import {useEffect, useRef, useState} from 'react';
import {FlaskConical, Activity, ArrowDownToLine, ArrowUpRight, ChevronRight, SquareTerminal, Layers3, Radio, Search, SlidersHorizontal, TestTube2, X} from 'lucide-react';
import type {Summary} from './types';

export const pages = [
 {id:'bench', label:'仿真实验台', Icon:Layers3},
 {id:'parameters', label:'模型参数', Icon:SlidersHorizontal},
 {id:'tuning', label:'PID 与飞控调参', Icon:Activity},
 {id:'real', label:'真实飞控', Icon:Radio},
 {id:'ide', label:'飞控 IDE', Icon:SquareTerminal},
 {id:'research', label:'科研实验', Icon:FlaskConical},
 {id:'results', label:'测试记录', Icon:TestTube2},
];

type Destination = {label:string; page?:string; element?:HTMLElement; action?:()=>void};

function finderRank(label:string, query:string){
 const normalizedQuery = query.trim().replace(/\s+/g,' ').toLowerCase();
 if(!normalizedQuery) return 0;
 const normalizedLabel = label.trim().replace(/\s+/g,' ').toLowerCase();
 const terms = normalizedQuery.split(' ');
 if(!terms.every(term=>normalizedLabel.includes(term))) return null;
 if(normalizedLabel===normalizedQuery) return 0;
 if(normalizedLabel.startsWith(normalizedQuery)) return 1;
 return 2;
}

export function Finder({navigate, help}:{navigate:(id:string)=>void; help:()=>void}) {
 const dialog = useRef<HTMLDialogElement>(null);
 const input = useRef<HTMLInputElement>(null);
 const [items,setItems] = useState<Destination[]>([]);
 const [query,setQuery] = useState('');
 const [selected,setSelected] = useState(0);
 const matches = items
  .map((item,index)=>({item,index,rank:finderRank(item.label,query)}))
  .filter(entry=>entry.rank!==null)
  .sort((a,b)=>(a.rank??3)-(b.rank??3) || a.index-b.index)
  .map(entry=>entry.item);

 function open(){
  const headings = document.querySelectorAll<HTMLElement>('main h2, main h3, main .card-label, main .tabs, main .tree-header, main summary, main .section-title');
  const sections = Array.from(headings).filter(el=>el.getClientRects().length).map(element=>({
   element, label:element.innerText.trim().replace(/\s+/g,' · ')
  }));
  const fields = Array.from(document.querySelectorAll<HTMLElement>('main .number-field, main .adjust-control'))
   .map(element=>({element,label:element.querySelector('input')?.getAttribute('aria-label') || ''}))
   .filter(field=>field.label);
  const manager=document.querySelector<HTMLButtonElement>('.ide-toolbar [data-project-manager]');
  const projects=manager?.disabled?[]:[{label:'飞控 IDE · 工程管理',page:'project',action:manager?()=>manager.click():undefined}];
  setItems([...sections, ...fields, ...pages.map(({label,id})=>({label,page:id})), ...projects, {label:'设置',page:'settings'}, {label:'接入说明'}]);
  setQuery('');
  setSelected(0);
  dialog.current?.showModal();
  input.current?.focus();
 }

 useEffect(()=>{
  function shortcut(event:KeyboardEvent){
   if(!(event.ctrlKey || event.metaKey) || event.key.toLowerCase()!=='k') return;
   if(dialog.current?.open){
    event.preventDefault();
    input.current?.select();
    return;
   }
   if(document.querySelector('dialog[open], .modal-backdrop, [aria-modal="true"]') ||
      (event.target instanceof HTMLElement && event.target.closest('.cm-editor,.monaco-editor'))) return;
   event.preventDefault();
   open();
  }
  window.addEventListener('keydown',shortcut);
  return ()=>window.removeEventListener('keydown',shortcut);
 },[]);
 useEffect(()=>{
  dialog.current?.querySelector('.chosen')?.scrollIntoView({block:'nearest'});
 },[selected,query,items]);

 function choose(item:Destination){
  dialog.current?.close();
  if(item.action){requestAnimationFrame(item.action);return;}
  if(item.element){
   let parent = item.element.parentElement;
   while(parent){
    if(parent instanceof HTMLDetailsElement) parent.open=true;
    parent=parent.parentElement;
   }
   requestAnimationFrame(()=>{
    item.element?.scrollIntoView({block:'center'});
    item.element?.animate([{backgroundColor:'#e1ac7644'},{backgroundColor:'transparent'}],1200);
   });
  }else if(item.page) navigate(item.page);
  else help();
 }

 return <>
  <button className="find-trigger" onClick={open} title="搜索页面和当前分区 (Ctrl+K)" aria-label="快速定位">
   <Search size={16}/><span>快速定位</span><kbd>Ctrl K</kbd>
  </button>
  <dialog ref={dialog} className="finder" aria-label="快速定位" onClick={event=>{
   if(event.target===event.currentTarget) dialog.current?.close();
  }}>
   <div className="find-input">
    <Search size={18}/>
    <input ref={input} aria-label="搜索页面和当前分区" placeholder="搜索页面和当前分区" value={query}
     onChange={event=>{setQuery(event.target.value);setSelected(0);}}
     onKeyDown={event=>{
      if(event.nativeEvent.isComposing || !matches.length) return;
      if(event.key==='Enter'){event.preventDefault();choose(matches[selected]);}
      if(['ArrowUp','ArrowDown'].includes(event.key)){
       event.preventDefault();
       setSelected((selected+(event.key==='ArrowDown'?1:-1)+matches.length)%matches.length);
      }
     }}/>
    <button aria-label="关闭搜索" onClick={()=>dialog.current?.close()}><X size={18}/></button>
   </div>
   <div className="find-list">
    {matches.map((item,i)=><button key={i} className={i===selected?'chosen':''} onClick={()=>choose(item)}>
     <small>{item.element?'当前页':'工作台'}</small>{item.label}<ArrowUpRight size={15}/>
    </button>)}
    {!matches.length && <p>未找到匹配的页面或分区</p>}
   </div>
  </dialog>
 </>;
}

export const initialFilter = {query:'',status:'',sort:'latest'};
type Filter = typeof initialFilter;
type HistoryProps = {
 runs:Summary[]; filter:Filter; change:(filter:Filter)=>void; open:(id:string)=>void;
 statusName:Record<string,string>; fmt:(value:unknown)=>string;
};

function outcome(run:Summary){
 return run.status==='completed' && run.settling_time_s===null ? 'unsettled' : run.status;
}

export function HistoryTable({runs,filter,change,open,statusName,fmt}:HistoryProps){
 const labels:Record<string,string> = {...statusName,unsettled:'未收敛'};
 const statuses = Array.from(new Set(runs.map(outcome)));
 if(filter.status && !statuses.includes(filter.status)) statuses.push(filter.status);
 const query = filter.query.trim().toLowerCase();
 const visible = runs.filter(run=>
  (!filter.status || outcome(run)===filter.status) &&
  [run.id,run.controller,run.created_at,run.scope].join(' ').toLowerCase().includes(query)
 );
 if(filter.sort==='oldest') visible.reverse();
 if(filter.sort==='rms') visible.sort((a,b)=>(a.rms_tilt_deg??Infinity)-(b.rms_tilt_deg??Infinity));
 if(filter.sort==='duration') visible.sort((a,b)=>b.duration_s-a.duration_s);

 return <>
  <div className="table-top">
   <h3>最近记录 <span>{visible.length} / {runs.length}</span></h3>
   <input type="search" aria-label="搜索记录" placeholder="日期、记录 ID 或控制器" value={filter.query}
    onChange={e=>change({...filter,query:e.target.value})}/>
   <select aria-label="筛选结果" value={filter.status} onChange={e=>change({...filter,status:e.target.value})}>
    <option value="">全部结果</option>
    {statuses.map(status=><option value={status} key={status}>{labels[status]||status}</option>)}
   </select>
   <select aria-label="记录排序" value={filter.sort} onChange={e=>change({...filter,sort:e.target.value})}>
    <option value="latest">最新优先</option><option value="oldest">最早优先</option>
    <option value="rms">RMS 从低到高</option><option value="duration">时长从长到短</option>
   </select>
   <button className="button secondary" onClick={()=>change(initialFilter)}>重置</button>
  </div>
  {!visible.length ? <p className="no-results">没有符合条件的记录</p> : <div className="history-scroll">
   <table><thead><tr><th>运行时间 / ID</th><th>结果</th><th>时长</th><th>误差 RMS</th><th>末态误差</th><th>控制器</th><th>导出</th><th/></tr></thead>
    <tbody>{visible.map(run=>{
     const status = outcome(run);
     return <tr key={run.id} onClick={()=>open(run.id)}>
      <td><button className="open-report" onClick={event=>{event.stopPropagation();open(run.id);}}>{run.created_at}</button><small>{run.id}{run.target_active&&<> · 目标 {run.target_x_deg}° / {run.target_y_deg}°</>}</small></td>
      <td><span className={'state-pill '+status}><i/>{labels[status]||status}</span></td>
      <td>{fmt(run.duration_s)} s</td><td>{fmt(run.rms_tilt_deg)}°</td><td>{fmt(run.final_tilt_deg)}°</td>
      <td><code title={run.controller}>{run.controller.slice(0,8)}</code></td>
      <td><a href={'/api/runs/'+encodeURIComponent(run.id)+'/csv'} onClick={e=>e.stopPropagation()} aria-label={'导出 CSV '+run.id} title="导出 CSV"><ArrowDownToLine size={16}/></a></td>
      <td><ChevronRight size={15}/></td>
     </tr>;
    })}</tbody>
   </table>
  </div>}
 </>;
}
