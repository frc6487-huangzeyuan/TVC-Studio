import {useMemo,useState} from 'react';

type Dependency={file:string;line:number;include:string;target:string|null;kind:string};
type Target={file:string;line?:number;column?:number};
type Props={dependencies:Dependency[];files:string[];onJump:(target:Target)=>void};

function Branch({name,graph,path,onJump}:{name:string;graph:Map<string,Dependency[]>;path:string[];onJump:(target:Target)=>void}){
 const [open,setOpen]=useState(false);
 const cycle=path.includes(name),children=graph.get(name)||[];
 if(cycle)return <span>{name}（循环引用）</span>;
 if(!children.length)return <button onClick={()=>onJump({file:name})}>{name}</button>;
 return <details open={open} onToggle={e=>setOpen(e.currentTarget.open)}>
  <summary>{name} · {children.length} 项</summary>
  {open&&<div className="ide-dependency-children">{children.map((edge,index)=><div key={index}>
   <button onClick={()=>onJump({file:edge.file,line:edge.line,column:1})}>↳ {edge.include} · {edge.file}:{edge.line}</button>
   {edge.target?<Branch name={edge.target} graph={graph} path={[...path,name]} onJump={onJump}/>:<small>外部或未解析</small>}
  </div>)}</div>}
 </details>;
}
export default function IdeDependencyTree({dependencies,files,onJump}:Props){
 const {graph,roots}=useMemo(()=>{
  const graph=new Map<string,Dependency[]>(),incoming=new Set<string>();
  for(const edge of dependencies){graph.set(edge.file,[...(graph.get(edge.file)||[]),edge]);if(edge.target)incoming.add(edge.target);}
  const roots=files.filter(name=>!incoming.has(name)),visited=new Set<string>();
  function visit(name:string){if(visited.has(name))return;visited.add(name);for(const edge of graph.get(name)||[])if(edge.target)visit(edge.target);}
  roots.forEach(visit);
  // Cyclic components may have no root; show one representative for each remaining component.
  for(const name of files)if(!visited.has(name)){roots.push(name);visit(name);}
  return {graph,roots};
 },[dependencies,files]);
 return <div className="ide-dependency-tree"><p>按 include 文本建立；条件编译、搜索路径及外部库未解析。</p>
  {roots.map(name=><Branch key={name} name={name} graph={graph} path={[]} onJump={onJump}/>)}
 </div>;
}
