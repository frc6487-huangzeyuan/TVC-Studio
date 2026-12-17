import {useMemo,useState} from 'react';
import {Check,X} from 'lucide-react';
import type {Files} from './IdeEditor';
import {accepts,analyzeSymbols,type SymbolRow} from './ideSymbols';

type SortKey='name'|'kind'|'type'|'value'|'location';
type SortState={key:SortKey;direction:'asc'|'desc'}|null;

type Props={
 files:Files;revision:number;active:string;
 readOnly:boolean;
 onJump:(item:SymbolRow,value?:boolean)=>void;
 onApply:(item:SymbolRow,value:string)=>void;
};

const batchSizes=[100,250,500,1000,0];
const batchKey='studio.ide.symbolBatchSize';

const collator=new Intl.Collator('zh-CN',{numeric:true,sensitivity:'base'});
const sortColumns:{key:SortKey;title:string}[]=[
 {key:'name',title:'名称'},
 {key:'kind',title:'类别'},
 {key:'type',title:'类型'},
 {key:'value',title:'初始值'},
 {key:'location',title:'源码位置'}
];

function numericValue(value:string){
 const match=/^([+-]?)(0[xX][\da-fA-F]+|0[bB][01]+|0[0-7]*|[1-9]\d*|(?:\d+\.\d*|\.\d+)(?:[eE][+-]?\d+)?|\d+[eE][+-]?\d+)(?:[uUlLfF]+)?$/.exec(value.trim());
 if(!match)return null;
 const [,sign,body]=match;
 const number=body.startsWith('0x')||body.startsWith('0X')?parseInt(body.slice(2),16)
  :body.startsWith('0b')||body.startsWith('0B')?parseInt(body.slice(2),2)
  :/^0[0-7]+$/.test(body)?parseInt(body,8):Number(body);
 return sign==='-'?-number:number;
}

function compareSymbols(a:SymbolRow,b:SymbolRow,key:SortKey){
 if(key==='location'){
  return collator.compare(a.file,b.file)||a.line-b.line||a.column-b.column;
 }
 return collator.compare(a[key],b[key]);
}

function SymbolEntry({item,onJump,onApply,readOnly}:Pick<Props,'onJump'|'onApply'|'readOnly'>&{item:SymbolRow}){
 const [draft,setDraft]=useState<string|null>(null);
 const valid=!readOnly&&draft!==null&&accepts(item,draft);
 const jump=()=>onJump(item);
 const inline=accepts(item,item.value);
 const edit=()=>inline?setDraft(item.value):onJump(item,true);
 const location=item.file+':'+item.line+':'+item.column;
 return <tr>
  <td><button title={item.scope?item.scope+'::'+item.name:item.name} onClick={jump}>
   {item.name}{item.scope&&<small>{item.scope}</small>}
  </button></td>
  <td data-kind={item.kind}>{item.kind}</td>
  <td title={item.type}>{item.type}</td>
  {draft===null?<td title={item.value}>{item.value||'—'}</td>:<td colSpan={2}>
   <form onSubmit={e=>{
    e.preventDefault();
    if(valid&&draft!==item.value){onApply(item,draft);setDraft(null);}
   }}>
    <input autoFocus disabled={readOnly} onFocus={e=>{
     const scroll=e.currentTarget.closest('.symbol-scroll');
     if(scroll)scroll.scrollLeft=scroll.scrollWidth;
    }} aria-label={'新值 '+item.name} aria-invalid={!valid} value={draft}
     onKeyDown={e=>{if(e.key==='Escape')setDraft(null);}} onChange={e=>setDraft(e.target.value)}/>
    <button title="应用到草稿" disabled={!valid||draft===item.value}><Check size={15}/></button>
    <button type="button" title="取消" onClick={()=>setDraft(null)}><X size={15}/></button>
   </form>
  </td>}
  {draft===null&&<td><button title={location} onClick={jump}>{location}</button></td>}
  <td className="symbol-actions"><div>
   {draft===null&&item.value&&<button disabled={readOnly} title={'修改 '+item.name} onClick={edit}>修改</button>}
   <button title={'跳转到 '+item.name} onClick={jump}>跳转</button>
  </div></td>
 </tr>;
}

export default function IdeConstants({files,revision,active,onJump,onApply,readOnly}:Props){
 const cache=useMemo(()=>new Map<string,{text:string;rows:SymbolRow[]}>(),[files]);
 const symbols=useMemo(()=>Object.entries(files).flatMap(([file,{text}])=>{
  const prior=cache.get(file);
  if(prior?.text===text)return prior.rows;
  const rows=analyzeSymbols(file,text);
  cache.set(file,{text,rows});
  return rows;
 }),[files,revision,cache]);
 const [query,setQuery]=useState('');
 const [kind,setKind]=useState('');
 const [local,setLocal]=useState(false);
 const [batch,setBatch]=useState(()=>{
  const saved=Number(localStorage.getItem(batchKey)??100);
  return batchSizes.includes(saved)?saved:100;
 });
 const [batches,setBatches]=useState(1);
 const [sort,setSort]=useState<SortState>(null);
 const filtered=useMemo(()=>{
  const terms=query.trim().toLowerCase().split(/\s+/);
  return symbols.filter(item=>{
   if(local&&item.file!==active||kind&&item.kind!==kind)return false;
   const haystack=[item.name,item.scope,item.type,item.value,item.file].join(' ').toLowerCase();
   return terms.every(term=>haystack.includes(term));
  });
 },[symbols,query,kind,local,active]);
 const sorted=useMemo(()=>{
  if(!sort)return filtered;
  const direction=sort.direction==='asc'?1:-1;
  return [...filtered].sort((a,b)=>{
   if(sort.key==='value'){
    const left=numericValue(a.value),right=numericValue(b.value);
    if(left!==null&&right!==null)return direction*(left-right);
    if(left!==null)return -1;
    if(right!==null)return 1;
   }
   return direction*compareSymbols(a,b,sort.key);
  });
 },[filtered,sort]);
 const visible=batch?sorted.slice(0,batch*batches):sorted;
 const toggleSort=(key:SortKey)=>setSort(current=>{
  if(current?.key!==key)return {key,direction:'asc'};
  return current.direction==='asc'?{key,direction:'desc'}:null;
 });
 return <div className="ide-symbols">
  <div className="symbol-tools">
   <input type="search" placeholder="搜索名称、作用域、类型、值或文件" aria-label="搜索常量和变量" value={query} onChange={e=>setQuery(e.target.value)}/>
   <select aria-label="声明类别" value={kind} onChange={e=>setKind(e.target.value)}>
    <option value="">全部类别</option>
    {['常量','变量','宏','枚举'].map(k=><option key={k}>{k}</option>)}
   </select>
   <button aria-pressed={local} onClick={()=>setLocal(!local)}>当前文件</button>
   <select aria-label="显示数量" title="每批显示数量" value={batch} onChange={e=>{
    setBatch(Number(e.target.value));
    setBatches(1);
    localStorage.setItem(batchKey,e.target.value);
   }}>
    {batchSizes.map(size=><option key={size} value={size}>{size?size+' 条 / 批':'显示全部'}</option>)}
   </select>
   <small>已显示 {visible.length} 条，共 {filtered.length} 条</small>
  </div>
  <div className="symbol-scroll" key={JSON.stringify([query,kind,local&&active,sort,batch])}>
   <table>
    <colgroup><col/><col style={{width:66}}/><col style={{width:'17%'}}/><col style={{width:'21%'}}/><col style={{width:'25%'}}/><col style={{width:100}}/></colgroup>
    <thead><tr>
     {sortColumns.map(({key,title})=>{
      const active=sort?.key===key?sort.direction:null;
      const action=active===null?title+'升序':active==='asc'?title+'降序':title+'恢复原序';
      return <th key={key} scope="col" aria-sort={active===null?'none':active==='asc'?'ascending':'descending'}>
       <button type="button" className="symbol-sort" data-direction={active??undefined} title={action} aria-label={action} onClick={()=>toggleSort(key)}>
        <span>{title}</span><span aria-hidden="true">{active==='asc'?'↑':active==='desc'?'↓':'↕'}</span>
       </button>
      </th>;
     })}
     <th scope="col">操作</th>
    </tr></thead>
    <tbody>{visible.map(item=><SymbolEntry key={JSON.stringify([item.file,item.start,item.name,item.type,item.value])} item={item} readOnly={readOnly} onJump={onJump} onApply={onApply}/>)}</tbody>
   </table>
   {!filtered.length&&<p>没有匹配的声明</p>}
   {visible.length<filtered.length&&<button onClick={()=>setBatches(n=>n+1)}>显示更多</button>}
  </div>
 </div>;
}

const assignment=/^([\w:$]+)\s*=\s*(.*)$/;
export function DebugValues({values,previous}:{values:string;previous?:string}){
 const old=new Map<string,string>();
 for(const line of previous?.trim().split('\n')??[]){
  const pair=assignment.exec(line);
  if(pair)old.set(pair[1],pair[2]);
 }
 const lines=values.trim().split('\n').filter(line=>line&&line!=='No arguments.'&&line!=='No locals.');
 if(!lines.length)return <small>当前作用域没有可显示的变量</small>;
 return <dl className="debug-values">{lines.map((line,index)=>{
  const pair=assignment.exec(line);
  if(!pair)return <div key={index}><dd>{line}</dd></div>;
  const [,name,value]=pair;
  const before=old.get(name);
  const changed=before!==undefined&&before!==value;
  return <div key={index}><dt>{name}</dt><dd className={changed?'debug-changed':''} title={changed?'上次值 '+before:undefined}>{value}</dd></div>;
 })}</dl>;
}
