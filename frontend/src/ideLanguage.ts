/// <reference types="vite/client" />
import * as monaco from 'monaco-editor/esm/vs/editor/editor.api';
import 'monaco-editor/esm/vs/editor/edcore.main';
import 'monaco-editor/esm/vs/basic-languages/cpp/cpp.contribution';
import EditorWorker from 'monaco-editor/esm/vs/editor/editor.worker?worker';

self.MonacoEnvironment={getWorker:()=>new EditorWorker()};

type Model=monaco.editor.ITextModel;
type Position={line:number;character:number};
type Range={start:Position;end:Position};
type Diagnostic={range:Range;message:string;severity:number};
type Completion={label:string;insertText?:string;detail?:string;filterText?:string;sortText?:string;textEdit?:{newText:string}};
type Location={uri:string;range:Range};
type Hover={contents:string|{value:string}|{value:string}[]};
export type Issue={file:string;line:number;column:number;message:string;error:boolean};

const range=(value:Range)=>new monaco.Range(value.start.line+1,value.start.character+1,value.end.line+1,value.end.character+1);
const uri=(model:Model)=>model.uri.toString().replace(/%3A/i,':');
const pathKey=(value:string)=>decodeURIComponent(value).toLowerCase();

export function languageSession(
 onStatus:(status:string)=>void,
 onIssues:(file:string,items:Issue[])=>void,
 resolveModel:(resource:monaco.Uri)=>Model|undefined
){
 const socket=new WebSocket('ws://'+location.host+'/api/ide/language');
 const opened=new Map<Model,{file:string;version:number}>();
 const waiting=new Map<number,(value:unknown)=>void>();
 const subscriptions:monaco.IDisposable[]=[];
 let ready=false,seq=0,closed=false;
 function send(method:string,params:unknown,id?:number){
  if(socket.readyState===WebSocket.OPEN)socket.send(JSON.stringify({jsonrpc:'2.0',method,params,id}));
 }
 function request<T>(method:string,params:unknown){
  return new Promise<T|null>(resolve=>{
   if(socket.readyState!==WebSocket.OPEN){resolve(null);return;}
   const id=++seq;
   const timer=setTimeout(()=>{waiting.delete(id);resolve(null);},5000);
   waiting.set(id,result=>{clearTimeout(timer);resolve(result as T|null);});
   send(method,params,id);
  });
 }
 function sync(model:Model){
  const entry=opened.get(model);
  if(!ready||!entry||model.isDisposed()||entry.version===model.getVersionId())return;
  const first=entry.version===0;
  entry.version=model.getVersionId();
  const textDocument={uri:uri(model),version:entry.version};
  if(first)send('textDocument/didOpen',{textDocument:{...textDocument,languageId:'cpp',text:model.getValue()}});
  else send('textDocument/didChange',{textDocument,contentChanges:[{text:model.getValue()}]});
 }
 function params(model:Model,p:monaco.Position){
  sync(model);
  return {textDocument:{uri:uri(model)},position:{line:p.lineNumber-1,character:p.column-1}};
 }
 socket.onopen=async()=>{
  const init=await request('initialize',{});
  if(!init||closed){socket.close();return;}
  send('initialized',{});
  ready=true;
  onStatus('clangd');
  opened.forEach((_,model)=>sync(model));
 };
 socket.onmessage=e=>{
  const msg=JSON.parse(e.data);
  if(msg.id!==undefined){
   waiting.get(msg.id)?.(msg.result??null);
   waiting.delete(msg.id);
  }
  if(msg.method!=='textDocument/publishDiagnostics')return;
  for(const [model,entry] of opened){
   if(model.isDisposed()||pathKey(msg.params.uri)!==pathKey(uri(model)))continue;
   if(msg.params.version!=null&&msg.params.version!==model.getVersionId())continue;
   const diagnostics:Diagnostic[]=msg.params.diagnostics;
   const issues=diagnostics.filter(d=>d.severity<=2);
   monaco.editor.setModelMarkers(model,'clangd',issues.map(d=>({
    ...range(d.range),message:d.message,source:'clangd',
    severity:d.severity===1?monaco.MarkerSeverity.Error:monaco.MarkerSeverity.Warning
   })));
   onIssues(entry.file,issues.map(d=>({file:entry.file,line:d.range.start.line+1,column:d.range.start.character+1,
    error:d.severity===1,message:d.message})));
  }
 };
 socket.onclose=()=>{
  ready=false;
  waiting.forEach(fn=>fn(null));waiting.clear();
  if(!closed)onStatus('clangd 离线');
 };
 subscriptions.push(monaco.languages.registerCompletionItemProvider('cpp',{
  triggerCharacters:['.',':','>'],
  async provideCompletionItems(model,p){
   if(!ready||!opened.has(model))return;
   const result=await request<{items:Completion[]}>('textDocument/completion',params(model,p));
   if(closed||model.isDisposed())return;
   const word=model.getWordUntilPosition(p);
   return {suggestions:(result?.items||[]).map(item=>({
    label:item.label.trim(),detail:item.detail,filterText:item.filterText,sortText:item.sortText,
    kind:monaco.languages.CompletionItemKind.Text,
    insertText:item.textEdit?.newText??item.insertText??item.label.trim(),
    range:new monaco.Range(p.lineNumber,word.startColumn,p.lineNumber,p.column)
   }))};
  }
 }),monaco.languages.registerHoverProvider('cpp',{
  async provideHover(model,p){
   if(!ready||!opened.has(model))return;
   const result=await request<Hover>('textDocument/hover',params(model,p));
   if(!result)return;
   const values=Array.isArray(result.contents)?result.contents:[result.contents];
   return {contents:values.map(item=>({value:typeof item==='string'?item:item.value}))};
  }
 }),monaco.languages.registerDefinitionProvider('cpp',{
  async provideDefinition(model,p){
   if(!ready||!opened.has(model))return;
   const result=await request<Location|Location[]>('textDocument/definition',params(model,p));
   if(!result)return;
   if(closed||model.isDisposed())return;
   // Monaco 预览定义前需要对应的文本模型，系统头文件不属于工程编辑范围。
   return (Array.isArray(result)?result:[result]).flatMap(item=>{
    const target=resolveModel(monaco.Uri.parse(item.uri));
    return target?[{uri:target.uri,range:range(item.range)}]:[];
   });
  }
 }));
 return {
  attach(model:Model,file:string){
   opened.set(model,{file,version:0});sync(model);
   let timer:ReturnType<typeof setTimeout>;
   model.onDidChangeContent(()=>{clearTimeout(timer);timer=setTimeout(()=>sync(model),250);});
   model.onWillDispose(()=>{
    clearTimeout(timer);
    if(ready)send('textDocument/didClose',{textDocument:{uri:uri(model)}});
    opened.delete(model);
   });
  },
  dispose(){
   closed=true;
   subscriptions.forEach(item=>item.dispose());
   socket.close();
  }
 };
}

export {monaco};
