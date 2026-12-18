/// <reference types="vite/client" />
import * as monaco from 'monaco-editor/esm/vs/editor/editor.api';
import 'monaco-editor/esm/vs/editor/edcore.main';
import 'monaco-editor/esm/vs/basic-languages/cpp/cpp.contribution';
import EditorWorker from 'monaco-editor/esm/vs/editor/editor.worker?worker';

self.MonacoEnvironment={getWorker:()=>new EditorWorker()};

type Model=monaco.editor.ITextModel;
type Position={line:number;character:number};
type Range={start:Position;end:Position};
type Diagnostic={range:Range;message:string;severity:number;code?:string|number;source?:string;tags?:number[];relatedInformation?:unknown[];data?:unknown};
type Completion={label:string;insertText?:string;detail?:string;filterText?:string;sortText?:string;textEdit?:{newText:string}};
type Location={uri:string;range:Range};
type HoverItem={kind?:string;language?:string;value:string};
type Hover={contents:string|HoverItem|(string|HoverItem)[];range?:Range};
type TextEdit={range:Range;newText:string};
type TextDocumentEdit={textDocument:{uri:string;version?:number|null};edits:TextEdit[]};
type WorkspaceEdit={changes?:Record<string,TextEdit[]>;documentChanges?:Array<TextDocumentEdit|{kind:string;uri?:string}>};
type CodeAction={title:string;kind?:string;diagnostics?:Diagnostic[];edit?:WorkspaceEdit;isPreferred?:boolean;disabled?:{reason:string};command?:unknown};
export type Issue={file:string;line:number;column:number;message:string;error:boolean};

const range=(value:Range)=>new monaco.Range(value.start.line+1,value.start.character+1,value.end.line+1,value.end.character+1);
const uri=(model:Model)=>model.uri.toString().replace(/%3A/i,':');
const pathKey=(value:string)=>decodeURIComponent(value).toLowerCase();
const heading=/^(?:function|param|variable|field|macro|type|namespace|class|struct|enum|method|constructor)\b(?!\s*:)/i;
const codeLike=(line:string)=>/^\s*(?:\/\/|\/\*|\*|#)|[;{}]|::|->|\b[a-zA-Z_]\w*\s*\([^)]*\)|^\s*(?:(?:static|const|inline|explicit|virtual|unsigned|signed|volatile)\s+)*(?:void|bool|char|short|int|long|float|double|size_t|u?int\d+_t|auto|std)\b/.test(line);

function fence(language:string,value:string){
 const longest=Math.max(0,...(value.match(/`+/g)||[]).map(item=>item.length));
 const marker='`'.repeat(Math.max(3,longest+1));
 return marker+language+'\n'+value.replace(/\s+$/,'')+'\n'+marker;
}
// clangd 在 plaintext 回退时仍会给出“标题 / 类型 / 代码”段落，这里转成 Monaco Markdown，代码块可继续语法着色。
function plaintextHover(value:string){
 const text=value.trim();
 if(!text)return '';
 const paragraphs=text.split(/\n{2,}/);
 if(paragraphs.length===1){
  if(heading.test(text)&&!text.includes('\n'))return '### '+text;
  return codeLike(text)?fence('cpp',text):text;
 }
 return paragraphs.map(paragraph=>{
  const lines=paragraph.split('\n').filter(Boolean);
  if(lines.length===1&&heading.test(lines[0]))return '### '+lines[0];
  return lines.some(codeLike)?fence('cpp',paragraph):paragraph;
 }).join('\n\n');
}
function hoverMarkdown(item:string|HoverItem){
 if(typeof item==='string')return item;
 if(item.kind==='plaintext')return plaintextHover(item.value);
 if(item.kind==='markdown')return item.value;
 if(item.language)return fence(item.language,item.value);
 return item.value;
}
function hoverContents(contents:Hover['contents']){
 return (Array.isArray(contents)?contents:[contents]).map(hoverMarkdown).filter(value=>value.trim().length>0)
  .map(value=>({value,supportHtml:false,supportThemeIcons:false,isTrusted:false}));
}
function hoverRange(value:Range|undefined,model:Model){
 if(!value)return undefined;
 const lastLine=model.getLineCount();
 const startLine=Math.min(lastLine,Math.max(1,value.start.line+1));
 const endLine=Math.min(lastLine,Math.max(1,value.end.line+1));
 const startColumn=Math.min(model.getLineMaxColumn(startLine),Math.max(1,value.start.character+1));
 const endColumn=Math.min(model.getLineMaxColumn(endLine),Math.max(1,value.end.character+1));
 if(endLine<startLine||(endLine===startLine&&endColumn<startColumn))return undefined;
 return new monaco.Range(startLine,startColumn,endLine,endColumn);
}
function markerSeverity(severity:number){
 const value=severity??1;
 return value===1?monaco.MarkerSeverity.Error:value===2?monaco.MarkerSeverity.Warning:
  value===3?monaco.MarkerSeverity.Info:monaco.MarkerSeverity.Hint;
}
function lspSeverity(severity:monaco.MarkerSeverity){
 return severity===monaco.MarkerSeverity.Error?1:severity===monaco.MarkerSeverity.Warning?2:
  severity===monaco.MarkerSeverity.Info?3:4;
}
function editRange(value:Range|undefined,model:Model){
 if(!value||!value.start||!value.end)return undefined;
 const lineCount=model.getLineCount();
 const valid=(point:Position)=>Number.isInteger(point.line)&&Number.isInteger(point.character)&&
  point.line>=0&&point.line<lineCount&&point.character>=0&&point.character<=model.getLineMaxColumn(point.line+1)-1;
 if(!valid(value.start)||!valid(value.end))return undefined;
 if(value.end.line<value.start.line||(value.end.line===value.start.line&&value.end.character<value.start.character))return undefined;
 return range(value);
}
function diagnosticMarker(diagnostic:Diagnostic,model:Model):monaco.editor.IMarkerData|undefined{
 const value=editRange(diagnostic.range,model);
 if(!value)return undefined;
 const code=diagnostic.code===undefined?undefined:typeof diagnostic.code==='string'?diagnostic.code:String(diagnostic.code);
 return {
  startLineNumber:value.startLineNumber,startColumn:value.startColumn,
  endLineNumber:value.endLineNumber,endColumn:value.endColumn,
  message:diagnostic.message,severity:markerSeverity(diagnostic.severity),
  source:diagnostic.source??'clangd',...(code?{code}:{})
 };
}
function diagnosticFromMarker(marker:monaco.editor.IMarkerData):Diagnostic{
 const code=typeof marker.code==='string'?marker.code:marker.code&&typeof marker.code==='object'?marker.code.value:undefined;
 return {
  range:{
   start:{line:marker.startLineNumber-1,character:marker.startColumn-1},
   end:{line:marker.endLineNumber-1,character:marker.endColumn-1}
  },
  message:marker.message,severity:lspSeverity(marker.severity),source:marker.source??'clangd',
  ...(code?{code}:{})
 };
}
function sameUri(left:string,right:string){
 try{return pathKey(left)===pathKey(right);}catch{return false;}
}
// 只接受当前文件内的文本编辑；任何跨文件修改、资源操作、过期版本或越界范围都整条拒绝。
function workspaceEdit(edit:WorkspaceEdit|undefined,model:Model,version:number):monaco.languages.WorkspaceEdit|undefined{
 if(!edit||typeof edit!=='object')return undefined;
 const current=uri(model);
 const edits:monaco.languages.IWorkspaceTextEdit[]=[];
 function collect(target:string,expected:number|null|undefined,items:TextEdit[]|undefined){
  if(!sameUri(target,current)||!Array.isArray(items))return false;
  if(expected!=null&&expected!==version)return false;
  for(const item of items){
   if(!item||typeof item.newText!=='string'||!item.range)return false;
   const value=editRange(item.range,model);
   if(!value)return false;
   edits.push({resource:model.uri,textEdit:{range:value,text:item.newText},versionId:expected??version});
  }
  return true;
 }
 if(edit.documentChanges!=null){
  if(!Array.isArray(edit.documentChanges))return undefined;
  for(const change of edit.documentChanges){
   const documentEdit=change as TextDocumentEdit;
   if(!documentEdit||typeof documentEdit!=='object'||!documentEdit.textDocument||
    typeof documentEdit.textDocument.uri!=='string'||!Array.isArray(documentEdit.edits))return undefined;
   if(!collect(documentEdit.textDocument.uri,documentEdit.textDocument.version,documentEdit.edits))return undefined;
  }
 }
 if(edit.changes!=null){
  if(!edit.changes||typeof edit.changes!=='object'||Array.isArray(edit.changes))return undefined;
  for(const [target,items] of Object.entries(edit.changes)){
   if(!collect(target,undefined,items))return undefined;
  }
 }
 return edits.length?{edits}:undefined;
}

export function languageSession(
 onStatus:(status:string)=>void,
 onIssues:(file:string,items:Issue[])=>void,
 resolveModel:(resource:monaco.Uri)=>Model|undefined
){
 const socket=new WebSocket('ws://'+location.host+'/api/ide/language');
 const opened=new Map<Model,{file:string;version:number}>();
 const published=new Map<Model,Diagnostic[]>();
 const waiting=new Map<number,(value:unknown)=>void>();
 const subscriptions:monaco.IDisposable[]=[];
 let ready=false,seq=0,closed=false;
 function send(method:string,params:unknown,id?:number){
  if(socket.readyState===WebSocket.OPEN)socket.send(JSON.stringify({jsonrpc:'2.0',method,params,id}));
 }
 function request<T>(method:string,params:unknown,token?:monaco.CancellationToken,timeout=5000){
  return new Promise<T|null>(resolve=>{
   if(socket.readyState!==WebSocket.OPEN||token?.isCancellationRequested){resolve(null);return;}
   const id=++seq;
   let settled=false;
   let cancel:monaco.IDisposable|undefined;
   const finish=(value:T|null)=>{
    if(settled)return;
    settled=true;
    clearTimeout(timer);
    cancel?.dispose();
    waiting.delete(id);
    resolve(value);
   };
   const timer=setTimeout(()=>{
    if(!waiting.delete(id))return;
    send('$/cancelRequest',{id});
    finish(null);
   },timeout);
   waiting.set(id,result=>finish(result as T|null));
   if(token)cancel=token.onCancellationRequested(()=>{
    if(!waiting.delete(id))return;
    send('$/cancelRequest',{id});
    finish(null);
   });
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
  const init=await request('initialize',{
   processId:null,
   clientInfo:{name:'TVC Studio IDE',version:'0.1.2'},
   capabilities:{
    textDocument:{
     synchronization:{didSave:false,dynamicRegistration:false},
     hover:{contentFormat:['markdown','plaintext']},
     completion:{completionItem:{snippetSupport:false,documentationFormat:['markdown','plaintext']}},
     definition:{linkSupport:false},
     codeAction:{codeActionLiteralSupport:{codeActionKind:{valueSet:['quickfix','refactor','source','source.fixAll']}},isPreferredSupport:true},
     publishDiagnostics:{relatedInformation:false}
    }
   }
  });
  if(!init||closed){socket.close();return;}
  send('initialized',{});
  ready=true;
  onStatus('clangd');
  opened.forEach((_,model)=>sync(model));
 };
 socket.onmessage=e=>{
  const msg=JSON.parse(e.data);
  if(msg.id!==undefined){
   waiting.get(msg.id)?.(msg.error?null:msg.result??null);
   waiting.delete(msg.id);
  }
  if(msg.method!=='textDocument/publishDiagnostics')return;
  for(const [model,entry] of opened){
   if(model.isDisposed()||pathKey(msg.params.uri)!==pathKey(uri(model)))continue;
   if(msg.params.version!=null&&msg.params.version!==model.getVersionId())continue;
   const diagnostics:Diagnostic[]=msg.params.diagnostics;
   published.set(model,diagnostics);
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
  async provideHover(model,p,token){
   if(!ready||!opened.has(model)||token.isCancellationRequested)return;
   const requestParams=params(model,p);
   const version=model.getVersionId();
   const result=await request<Hover>('textDocument/hover',requestParams,token,4000);
   if(!result||closed||!ready||!opened.has(model)||model.isDisposed()||token.isCancellationRequested||model.getVersionId()!==version)return;
   const contents=hoverContents(result.contents);
   if(!contents.length)return;
   const hover:monaco.languages.Hover={contents};
   const selected=hoverRange(result.range,model);
   if(selected)hover.range=selected;
   return hover;
  }
 }),monaco.languages.registerCodeActionProvider('cpp',{
  async provideCodeActions(model,selection,context,token){
   if(!ready||!opened.has(model)||token.isCancellationRequested)return;
   if(context.only&&!context.only.startsWith('quickfix'))return;
   const cached=published.get(model)||[];
   const selected:Diagnostic[]=[];
   const used=new Set<number>();
   for(const marker of context.markers){
    if(marker.source!=='clangd')continue;
    const same=(diagnostic:Diagnostic)=>diagnostic.range.start.line===marker.startLineNumber-1&&
     diagnostic.range.start.character===marker.startColumn-1&&
     diagnostic.range.end.line===marker.endLineNumber-1&&
     diagnostic.range.end.character===marker.endColumn-1;
    let index=cached.findIndex((diagnostic,position)=>!used.has(position)&&same(diagnostic)&&diagnostic.message===marker.message);
    if(index<0)index=cached.findIndex((diagnostic,position)=>!used.has(position)&&same(diagnostic));
    if(index>=0){
     used.add(index);
     if(!selected.includes(cached[index]))selected.push(cached[index]);
    }else{
     const fallback=diagnosticFromMarker(marker);
     if(!selected.some(item=>item.range.start.line===fallback.range.start.line&&item.range.start.character===fallback.range.start.character&&item.message===fallback.message)){
      selected.push(fallback);
     }
    }
   }
   if(!selected.length){
    for(const diagnostic of cached){
     const value=range(diagnostic.range);
     const endsBefore=value.endLineNumber<selection.startLineNumber||
      (value.endLineNumber===selection.startLineNumber&&value.endColumn<selection.startColumn);
     const startsAfter=selection.endLineNumber<value.startLineNumber||
      (selection.endLineNumber===value.startLineNumber&&selection.endColumn<value.startColumn);
     if(!endsBefore&&!startsAfter)selected.push(diagnostic);
    }
   }
   let requestRange={
    start:{line:selection.startLineNumber-1,character:selection.startColumn-1},
    end:{line:selection.endLineNumber-1,character:selection.endColumn-1}
   };
   // clangd 有时把缺失分号的红线标到下一行首字符。行尾也请求同一条修复。
   if(!selected.length&&selection.startColumn===model.getLineMaxColumn(selection.startLineNumber)){
    const next=cached.find(d=>d.range.start.line===selection.startLineNumber&&
     d.range.start.character===0&&/expected ';'/i.test(d.message));
    if(next){
     selected.push(next);
     requestRange=next.range;
    }
   }
   if(!selected.length)return;
   sync(model);
   const version=model.getVersionId();
   const result=await request<CodeAction[]>('textDocument/codeAction',{
    textDocument:{uri:uri(model)},range:requestRange,
    context:{diagnostics:selected,only:['quickfix']}
   },token,4000);
   if(!result||closed||!ready||!opened.has(model)||model.isDisposed()||token.isCancellationRequested||model.getVersionId()!==version)return;
   const actions:monaco.languages.CodeAction[]=[];
   for(const action of Array.isArray(result)?result:[]){
    if(!action||typeof action!=='object'||typeof action.title!=='string'||!action.edit||action.disabled)continue;
    if(action.kind&&action.kind!=='quickfix'&&!action.kind.startsWith('quickfix.'))continue;
    const monacoEdit=workspaceEdit(action.edit,model,version);
    if(!monacoEdit)continue;
    const mapped:monaco.languages.CodeAction={title:action.title,kind:'quickfix',edit:monacoEdit};
    if(action.isPreferred)mapped.isPreferred=true;
    const diagnostics=(action.diagnostics?.length?action.diagnostics:selected)
     .map(diagnostic=>diagnosticMarker(diagnostic,model))
     .filter((marker):marker is monaco.editor.IMarkerData=>Boolean(marker));
    if(diagnostics.length)mapped.diagnostics=diagnostics;
    actions.push(mapped);
   }
   return {actions,dispose(){}};
  }
 },{providedCodeActionKinds:['quickfix']}),monaco.languages.registerDefinitionProvider('cpp',{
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
   published.delete(model);
   opened.set(model,{file,version:0});sync(model);
   let timer:ReturnType<typeof setTimeout>;
   model.onDidChangeContent(()=>{clearTimeout(timer);timer=setTimeout(()=>sync(model),250);});
   model.onWillDispose(()=>{
    clearTimeout(timer);
    if(ready)send('textDocument/didClose',{textDocument:{uri:uri(model)}});
    opened.delete(model);
    published.delete(model);
   });
  },
  dispose(){
   closed=true;
   subscriptions.forEach(item=>item.dispose());
   published.clear();
   socket.close();
  }
 };
}

export {monaco};
