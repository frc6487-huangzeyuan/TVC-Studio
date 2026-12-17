import {cppLanguage} from '@codemirror/lang-cpp';
import type {SyntaxNode} from '@lezer/common';

export type SymbolRow={
 file:string;line:number;column:number;kind:'宏'|'常量'|'变量'|'枚举';
 name:string;nameStart:number;scope:string;type:string;value:string;start:number;end:number;
};

const integer=/^[+-]?(?:0[xX][\da-fA-F]+|0[bB][01]+|0[0-7]*|[1-9]\d*)(?:[uU](?:ll|LL|l|L)?|(?:ll|LL|l|L)[uU]?)?$/;
const decimal=/^[+-]?(?:(?:\d+\.\d*|\.\d+)(?:[eE][+-]?\d+)?|\d+[eE][+-]?\d+)[fFlL]?$/;
const boolean=/^(?:true|false)$/;

export function accepts(row:SymbolRow,value:string){
 if(boolean.test(row.value))return boolean.test(value);
 if(!integer.test(row.value)&&!decimal.test(row.value))return false;
 if(/[*&\[]/.test(row.type))return false;
 if(/^(?:unsigned\b|uint\d+_t\b|size_t\b)/.test(row.type)&&value.startsWith('-'))return false;
 if(integer.test(value))return true;
 return decimal.test(value)&&(decimal.test(row.value)||/\b(?:float|double)\b/.test(row.type));
}

function children(node:SyntaxNode){
 const list:SyntaxNode[]=[];
 for(let child=node.firstChild;child;child=child.nextSibling){
  if(!child.name.endsWith('Comment'))list.push(child);
 }
 return list;
}

const declarators=new Set(['Identifier','FieldIdentifier','ArrayDeclarator','PointerDeclarator','ReferenceDeclarator','InitDeclarator','FunctionDeclarator']);

export function analyzeSymbols(file:string,text:string){
 const rows:SymbolRow[]=[];
 const read=(node:SyntaxNode)=>text.slice(node.from,node.to);
 function scopeOf(node:SyntaxNode){
  const levels:string[]=[];
  for(let parent=node.parent;parent;parent=parent.parent){
   let id:SyntaxNode|null=null;
   switch(parent.name){
    case 'FunctionDefinition':
     id=parent.getChild('FunctionDeclarator')?.firstChild??null;
     break;
    case 'NamespaceDefinition':
     id=parent.getChild('Identifier');
     break;
    case 'ClassSpecifier':
    case 'StructSpecifier':
    case 'UnionSpecifier':
    case 'EnumSpecifier':
     id=parent.getChild('TypeIdentifier');
   }
   if(id)levels.unshift(read(id));
  }
  return levels.join('::');
 }
 let line=1,lineStart=0;
 function add(name:SyntaxNode,kind:SymbolRow['kind'],type:string,init?:SyntaxNode){
  let next=text.indexOf('\n',lineStart);
  while(next>=0&&next<name.from){
   lineStart=next+1;
   line++;
   next=text.indexOf('\n',lineStart);
  }
  const raw=init?read(init):'';
  const value=raw.trim();
  const start=(init?.from??name.to)+raw.length-raw.trimStart().length;
  rows.push({file,line,column:name.from-lineStart+1,kind,name:read(name),nameStart:name.from,scope:kind==='宏'?'':scopeOf(name),type,value,start,end:start+value.length});
 }

 cppLanguage.parser.parse(text).iterate({enter(ref){
  if(!['PreprocDirective','Enumerator','Declaration','FieldDeclaration'].includes(ref.name))return;
  const nodes=children(ref.node);
  const [first,second,third]=nodes;
  if(ref.name==='PreprocDirective'){
   if(!nodes.some(n=>n.type.isError)&&first?.name==='#define'&&second?.name==='Identifier'&&third?.name==='PreprocArg'){
    add(second,'宏','#define',third);
   }
   return false;
  }
  if(ref.name==='Enumerator'){
   if(first?.name==='Identifier')add(first,'枚举','enum',second);
   return false;
  }
  const index=nodes.findIndex(node=>declarators.has(node.name));
  if(index<1||nodes.some(n=>n.type.isError||n.name==='typedef'))return;
  const specifiers=nodes.slice(0,index).map(read);
  const base=specifiers.filter(t=>!['static','inline','extern','constexpr','const','volatile','mutable','register','thread_local'].includes(t)).join(' ');
  const constant=specifiers.includes('constexpr')||specifiers.includes('const');
  for(let i=index;i<nodes.length;i++){
   const node=nodes[i];
   if(!declarators.has(node.name)||node.name==='FunctionDeclarator')continue;
   let decl=node,init:SyntaxNode|undefined;
   if(node.name==='InitDeclarator'){
    [decl,init]=children(node);
   }else if(ref.name==='FieldDeclaration'&&nodes[i+1]&&nodes[i+1].name!==','){
    init=nodes[++i];
   }
   if(!decl||init?.type.isError)continue;
   let name:SyntaxNode|null=decl;
   while(name&&['PointerDeclarator','ReferenceDeclarator','ArrayDeclarator'].includes(name.name)){
    name=children(name).find(n=>declarators.has(n.name))??null;
   }
   if(!name||!['FieldIdentifier','Identifier'].includes(name.name))continue;
   const suffix=text.slice(decl.from,name.from)+text.slice(name.to,decl.to);
   const pointer=decl.name==='PointerDeclarator'||decl.name==='ReferenceDeclarator';
   const immutable=pointer?specifiers.includes('constexpr')||/\*\s*const\b/.test(suffix):constant;
   const type=(pointer&&specifiers.includes('const')?'const ':'')+base;
   add(name,immutable?'常量':'变量',(type+' '+suffix).trim(),init);
  }
 }});
 return rows;
}
