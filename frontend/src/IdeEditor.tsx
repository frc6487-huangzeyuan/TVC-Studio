import {useEffect,useRef,useState} from 'react';
import {ChevronRight,FileCode2,Folder,Search,X,Replace,Braces} from 'lucide-react';
import {languageSession,monaco} from './ideLanguage';
import {editorOptions,palette,type Preferences} from './appearance';
import type {Issue} from './ideLanguage';
import './ideHover.css';

export type Source={version:string;content:string;eol:string;text:string;conflict?:boolean};
export type Files=Record<string,Source>;
export type Breakpoint={file:string;line:number;condition:string};
export type Target={file:string;line?:number;column?:number};
export type EditorHandle={
 jump:(target:Target)=>void;
 selectSource:(file:string,start:number,length:number)=>void;
 update:(file:string,text:string)=>void;
 search:(all:boolean)=>void;
 position:()=>monaco.IPosition|null;
 focused:()=>string;
};
type Props={
 prefs:Preferences; positions:Record<string,monaco.IPosition>;
 files:Files; root:string; host:React.MutableRefObject<EditorHandle|null>; active:string;
 tabs:string[]; split:string; dark:boolean; sidebar:boolean; busy:boolean; compare?:string;
 onChange:()=>void;open:(file:string)=>void;close:(file:string)=>void;
 breaks:Breakpoint[];toggleBreakpoint:(file:string,line:number)=>void;stopped?:Target;
 issues:(file:string,issues:Issue[])=>void;markers:Issue[];setLanguage:(status:string)=>void;
};

function outline(text:string){
 return text.split('\n').map((line,index)=>{
  const match=line.match(/^\s*(?:template\s*<[^>]+>\s*)?(?:[\w:*&<>]+\s+)+([a-zA-Z_]\w*)\s*\([^;]*\)\s*(?:const\s*)?(?:\{|$)/);
  return match&&!/^\s*(?:return|if|while|for|switch)\b/.test(line)?{name:match[1],line:index+1}:null;
 }).filter(item=>item!==null);
}

const hoverOptions={enabled:true,delay:180,sticky:true,hidingDelay:200,above:false};

export default function IdeEditor(props:Props){
 const {files,root,active,tabs,host,sidebar,compare,dark,busy}=props;
 const container=useRef<HTMLDivElement>(null),diffContainer=useRef<HTMLDivElement>(null);
 const splitHost=useRef<HTMLDivElement>(null);
 const diffEditor=useRef<monaco.editor.IStandaloneDiffEditor|null>(null);
 const splitEditor=useRef<monaco.editor.IStandaloneCodeEditor|null>(null);
 const editor=useRef<monaco.editor.IStandaloneCodeEditor|null>(null);
 const models=useRef(new Map<string,monaco.editor.ITextModel>());
 const latest=useRef(props);latest.current=props;
 const [query,setQuery]=useState(''),[all,setAll]=useState(false),[replacement,setReplacement]=useState('');
 const input=useRef<HTMLInputElement>(null);
 const [cursor,setCursor]=useState({lineNumber:1,column:1});
 const [folded,setFolded]=useState<string[]>([]);
 const [expanded,setExpanded]=useState(true);
 const current=files[active];

 useEffect(()=>{
  const instance=monaco.editor.create(container.current!,{
   model:null,theme:latest.current.dark?'vs-dark':'vs',automaticLayout:true,
   ...editorOptions(latest.current.prefs),fontLigatures:true,scrollBeyondLastLine:false,tabSize:2,
   lineNumbersMinChars:3,padding:{top:9},glyphMargin:true,folding:true,occurrencesHighlight:'off',
   bracketPairColorization:{enabled:true},smoothScrolling:true,stickyScroll:{enabled:false},
   unicodeHighlight:{ambiguousCharacters:false,nonBasicASCII:false},
   fixedOverflowWidgets:true,hover:hoverOptions,readOnly:latest.current.busy,
  });
  editor.current=instance;
  const states=new Map<string,monaco.editor.ICodeEditorViewState>();
  const cache=models.current;
  const projectUri=monaco.Uri.parse(root);
  const paths=new Map(Object.keys(files).map(file=>[monaco.Uri.joinPath(projectUri,file).fsPath.toLowerCase(),file]));
  const service=languageSession(
   status=>latest.current.setLanguage(status),
   (file,items)=>latest.current.issues(file,items),
   resource=>{
    const name=paths.get(resource.fsPath.toLowerCase());
    return name?modelFor(name):undefined;
   }
  );
  function modelFor(file:string):monaco.editor.ITextModel{
   const existing=cache.get(file);
   if(existing)return existing;
   const model=monaco.editor.createModel(files[file].text,'cpp',monaco.Uri.joinPath(projectUri,file));
   cache.set(file,model);
   service.attach(model,file);
   model.onDidChangeContent(()=>{
    files[file].text=model.getValue();
    latest.current.onChange();
   });
   return model;
  }
  let selected='';
  function jump({file,line,column=1}:Target){
   if(!files[file])return;
   if(selected!==file){
    const previous=instance.saveViewState();
    if(selected&&previous)states.set(selected,previous);
    selected=file;
    const savedPosition=latest.current.positions[file];
    instance.setModel(modelFor(file));
    const state=states.get(file);
    if(state)instance.restoreViewState(state);
    else if(savedPosition){
     instance.setPosition(savedPosition);
     instance.revealPositionInCenter(savedPosition);
    }
    latest.current.open(file);
   }
   if(line){
    instance.setPosition({lineNumber:line,column});
    instance.revealLineInCenter(line);
   }
   setCursor(instance.getPosition()||{lineNumber:1,column:1});
  }
  const opener=monaco.editor.registerEditorOpener({
   openCodeEditor(_source,resource,position){
    const file=paths.get(resource.fsPath.toLowerCase());
    if(!file)return false;
    jump({
     file,line:position&&('lineNumber' in position?position.lineNumber:position.startLineNumber),
     column:position&&('column' in position?position.column:position.startColumn)
    });
    return true;
   }
  });
  instance.onMouseDown(event=>{
   if(event.target.type===monaco.editor.MouseTargetType.GUTTER_GLYPH_MARGIN&&event.target.position){
    latest.current.toggleBreakpoint(selected,event.target.position.lineNumber);
   }
  });
  instance.onDidChangeCursorPosition(event=>{
   if(selected)latest.current.positions[selected]=event.position;
   setCursor(event.position);
  });
  host.current={jump,focused:()=>splitEditor.current?.hasTextFocus()?latest.current.split:selected,position:()=>instance.getPosition(),
   selectSource(file,start,length){
    jump({file});
    const model=modelFor(file);
    const from=model.getPositionAt(start);
    const to=model.getPositionAt(start+length);
    const range=new monaco.Range(from.lineNumber,from.column,to.lineNumber,to.column);
    instance.setSelection(range);
    instance.revealRangeInCenter(range);
    requestAnimationFrame(()=>instance.focus());
   },
   update(file,text){
    const model=modelFor(file);
    model.pushStackElement();
    model.pushEditOperations([],[{range:model.getFullModelRange(),text}],()=>null);
    model.pushStackElement();
   },
   search(global){setAll(global);setQuery('');requestAnimationFrame(()=>input.current?.focus());}
  };
  jump({file:latest.current.active});
  return ()=>{
   opener.dispose();service.dispose();instance.dispose();
   cache.forEach(model=>model.dispose());cache.clear();host.current=null;editor.current=null;
  };
 },[files,root,host]);
 useEffect(()=>{
  const decorations=props.breaks.filter(point=>point.file===active).map(point=>({
   range:new monaco.Range(point.line,1,point.line,1),
   options:{glyphMarginClassName:'ide-breakpoint',glyphMarginHoverMessage:{value:point.condition||'断点'}}
  }));
  const line=props.stopped?.file===active&&props.stopped.line;
  const stopped=line?[{range:new monaco.Range(line,1,line,1),options:{isWholeLine:true,className:'ide-stopped'}}]:[];
  const collection=editor.current?.createDecorationsCollection([...decorations,...stopped]);
  return ()=>collection?.clear();
 },[props.breaks,props.stopped,active,files]);
 useEffect(()=>{
  const base=dark?'vs-dark':'vs';
  if(props.prefs.editorTheme!=='auto'||props.prefs.scheme==='studio'){
   monaco.editor.setTheme(base);
   return;
  }
  const [bg,surface,text,accent,secondary]=palette(props.prefs.scheme,dark);
  monaco.editor.defineTheme('studio-palette',{
   base,inherit:true,
   rules:[
    {token:'comment',foreground:dark?'95C89A':'23652B'},
    {token:'type',foreground:secondary.slice(1)},
    {token:'type.identifier',foreground:secondary.slice(1)},
    {token:'namespace',foreground:secondary.slice(1)},
    {token:'class',foreground:secondary.slice(1)}
   ],
   colors:{
    'editor.background':surface,'editor.foreground':text,'editorGutter.background':surface,
    'editor.lineHighlightBackground':bg,'editorLineNumber.foreground':accent,
    'editor.selectionBackground':accent+'40','editorCursor.foreground':accent,
    'editorHoverWidget.background':surface,'editorHoverWidget.foreground':text,
    'editorHoverWidget.border':accent+'66','editorHoverWidget.statusBarBackground':bg,
    'editor.hoverHighlightBackground':accent+'33',
    'textCodeBlock.background':bg,'textLink.foreground':accent,'textLink.activeForeground':accent,
    'editorWidget.background':surface,'editorWidget.foreground':text,'editorWidget.border':accent+'55',
    'focusBorder':accent+'88'
   }
  });
  monaco.editor.setTheme('studio-palette');
 },[dark,props.prefs.scheme,props.prefs.editorTheme]);
 useEffect(()=>{
  if(!splitHost.current||!props.split||compare!==undefined)return;
  const model=models.current.get(props.split);
  if(!model)return;
  const second=monaco.editor.create(splitHost.current,{
   model,automaticLayout:true,readOnly:latest.current.busy,...editorOptions(latest.current.prefs),
   lineNumbersMinChars:3,scrollBeyondLastLine:false,occurrencesHighlight:'off',
   fixedOverflowWidgets:true,hover:hoverOptions
  });
  splitEditor.current=second;
  return ()=>{second.dispose();splitEditor.current=null;};
 },[props.split,compare,files]);
 useEffect(()=>{
  editor.current?.updateOptions({readOnly:busy});
  splitEditor.current?.updateOptions({readOnly:busy});
 },[busy]);
 useEffect(()=>{
  host.current?.jump({file:active});
  document.querySelector('.ide-tabs .selected')?.scrollIntoView({block:'nearest',inline:'nearest'});
 },[active,host]);
 useEffect(()=>{
  if(compare===undefined)return;
  const diff=monaco.editor.createDiffEditor(diffContainer.current!,{
   automaticLayout:true,readOnly:true,...editorOptions(latest.current.prefs),renderSideBySide:false,scrollBeyondLastLine:false,
   fixedOverflowWidgets:true,hover:hoverOptions
  });
  const original=monaco.editor.createModel(compare,'cpp');
  diff.setModel({original,modified:models.current.get(active)!});
  diffEditor.current=diff;
  return ()=>{diffEditor.current=null;diff.dispose();original.dispose();};
 },[active,compare,files]);
 useEffect(()=>{
  const options=editorOptions(props.prefs);
  editor.current?.updateOptions(options);
  splitEditor.current?.updateOptions(options);
  diffEditor.current?.updateOptions(options);
 },[props.prefs]);
 useEffect(()=>{
  for(const [file,model] of models.current){
   monaco.editor.setModelMarkers(model,'compiler',props.markers.filter(item=>item.file===file).map(item=>({
    source:'编译器',message:item.message,startLineNumber:item.line,endLineNumber:item.line,
    startColumn:item.column,endColumn:item.column+1,severity:item.error?monaco.MarkerSeverity.Error:monaco.MarkerSeverity.Warning
   })));
  }
 },[props.markers,active]);

 const names=Object.keys(files);
 const body=query.toLowerCase();
 const hits=all&&query?names.flatMap(file=>files[file].text.split('\n').flatMap((line,index)=>{
  const column=line.toLowerCase().indexOf(body)+1;
  return column?[{file,line:index+1,column,text:line.trim()}]:[];
 })):[];
 function replaceAll(){
  if(!query||!hits.length||busy)return;
  const affected=Array.from(new Set(hits.map(hit=>hit.file)));
  if(!confirm('替换 '+affected.length+' 个文件中的全部匹配项？修改将保留为草稿。'))return;
  const pattern=new RegExp(query.replace(/[.*+?^$\x7b\x7d()|[\]\\]/g,'\\$&'),'gi');
  for(const file of affected)host.current?.update(file,files[file].text.replace(pattern,()=>replacement));
 }
 function tree(paths:string[],prefix=''):React.ReactNode{
  const groups=new Set(paths.filter(name=>name.slice(prefix.length).includes('/')).map(name=>prefix+name.slice(prefix.length).split('/')[0]+'/'));
  return <>
   {Array.from(groups).map(group=><div key={group}>
    <button className="ide-folder" onClick={()=>setFolded(old=>old.includes(group)?old.filter(s=>s!==group):[...old,group])}>
     <ChevronRight size={12} style={{transform:folded.includes(group)?'':'rotate(90deg)'}}/><Folder size={14}/>{group.slice(prefix.length,-1)}
    </button>
    {(!folded.includes(group)||query)&&<div className="ide-children">{tree(paths.filter(file=>file.startsWith(group)),group)}</div>}
   </div>)}
   {paths.filter(file=>!file.slice(prefix.length).includes('/')).map(file=>
    <button key={file} className={file===active?'selected':''} title={file} onClick={()=>host.current?.jump({file})}>
     <FileCode2 size={14}/><span>{file.slice(prefix.length)}</span>{files[file].text!==files[file].content&&<i/>}
    </button>)}
  </>;
 }
 const filtered=names.filter(file=>file.toLowerCase().includes(body));
 const [hoverBg,hoverSurface,hoverText,hoverAccent,hoverTeal]=palette(props.prefs.scheme,dark);
 const editorStyle={
  '--ide-bg':hoverBg,'--ide-surface':hoverSurface,'--ide-text':hoverText,
  '--ide-accent':hoverAccent,'--ide-teal':hoverTeal
 } as React.CSSProperties;
 return <>
  {sidebar&&<div className="ide-explorer">
   <div className="ide-section"><strong>{all?'全局搜索':'工程文件'}</strong>
    <button title={all?'返回文件树':'全局搜索 Ctrl+Shift+F'} onClick={()=>host.current?.search(!all)}>{all?<X size={15}/>:<Search size={15}/>}</button>
   </div>
   <input type="search" ref={input} aria-label={all?'搜索工程内容':'查找文件'} placeholder={all?'搜索工程内容':'查找文件  Ctrl+P'} value={query}
    onChange={e=>setQuery(e.target.value)} onKeyDown={e=>{
     if(e.key==='Enter'&&!e.nativeEvent.isComposing){
      e.preventDefault();
      const dest=all?hits[0]:{file:filtered[0]};
      if(dest?.file){host.current?.jump(dest);requestAnimationFrame(()=>editor.current?.focus());}
     }
    }}/>
   {all&&<div className="ide-replace"><input placeholder="替换为" aria-label="替换为" value={replacement} onChange={e=>setReplacement(e.target.value)}/>
    <button title="全部替换" disabled={!hits.length||busy} onClick={replaceAll}><Replace size={15}/></button></div>}
   <div className="ide-tree">
    {all?hits.slice(0,300).map(hit=><button className="ide-hit" key={hit.file+':'+hit.line} onClick={()=>host.current?.jump(hit)}>
     <small>{hit.file}:{hit.line}</small><span>{hit.text}</span></button>):tree(filtered)}
    {query&&!(all?hits.length:filtered.length)&&<p>无匹配结果</p>}
    {hits.length>300&&<p>显示前 300 行</p>}
   </div>
   <button className="ide-section" aria-expanded={expanded} onClick={()=>setExpanded(!expanded)}>函数大纲<ChevronRight size={14} style={{transform:expanded?'rotate(90deg)':''}}/></button>
   {expanded&&<div className="ide-outline">{outline(current.text).map(symbol=>
    <button key={symbol.line} onClick={()=>host.current?.jump({file:active,line:symbol.line})}>
     <Braces size={13}/><span>{symbol.name}</span><small>{symbol.line}</small>
    </button>)}</div>}
  </div>}
  <div className="ide-code" data-editor-theme={dark?'dark':'light'} style={editorStyle}>
   <div className="ide-tabs">{tabs.map(file=><div key={file} className={active===file?'selected':''}>
    <button title={file} onClick={()=>host.current?.jump({file})}>{files[file].text!==files[file].content&&<i/>}{file.split('/').pop()}</button>
    <button title={'关闭 '+file} onClick={()=>props.close(file)} disabled={busy}><X size={13}/></button>
   </div>)}</div>
   <div className="ide-panes" hidden={compare!==undefined}>
    <div className="ide-monaco" ref={container}/>
    {props.split&&<div className="ide-secondary"><small>{props.split}</small><div className="ide-monaco" ref={splitHost}/></div>}
   </div>
   {compare!==undefined&&<div className="ide-monaco" ref={diffContainer}/>}
   <div className="ide-status"><span>{active}</span><span>{cursor.lineNumber} : {cursor.column}</span><span>UTF-8</span><span>{current.eol}</span><span>C++</span></div>
  </div>
 </>;
}
