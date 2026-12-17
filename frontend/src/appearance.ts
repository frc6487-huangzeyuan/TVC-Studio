import {useEffect,useLayoutEffect,useState} from 'react';

export const uiFonts={
 default:['默认字体','Inter,"Segoe UI","Microsoft YaHei UI","Microsoft YaHei",sans-serif'],
 yahei:['微软雅黑','"Microsoft YaHei","微软雅黑",sans-serif'],
 deng:['等线','DengXian,"等线","Microsoft YaHei UI",sans-serif'],
 song:['宋体','SimSun,"宋体",serif'],
 system:['系统字体','system-ui,sans-serif']
};
export const codeFonts=['Cascadia Code','Cascadia Mono','Consolas','Courier New'];
export const colors=[
 ['默认',''],['海蓝','#1665d8'],['青碧','#00857a'],['松绿','#258046'],
 ['紫藤','#7746cf'],['玫红','#c43568'],['琥珀','#bb600a']
];
// 颜色依次为工作区、面板、正文、主色、第二条图表曲线。
type Swatch=[string,string,string,string,string];
type Scheme={id:string;name:string;light:Swatch;dark:Swatch};
export const schemes:Scheme[]=[
 {id:'studio',name:'经典',light:['#f3f6fa','#ffffff','#162338','#225bda','#007e83'],dark:['#12161a','#171f29','#e5e9ed','#efbb83','#79c6c5']},
 {id:'ocean',name:'深海',light:['#deedf7','#f8fcff','#0e304a','#0064a2','#9e4f17'],dark:['#061527','#102940','#def4ff','#57caff','#ffbd77']},
 {id:'pine',name:'松林',light:['#e2efe8','#f9fdf9','#183929','#176841','#7254b8'],dark:['#0a1b16','#142e24','#dcf3e5','#79dfab','#d7afff']},
 {id:'iris',name:'鸢尾',light:['#ede8fc','#fcfaff','#332653','#6945bd','#007984'],dark:['#17112b','#281e43','#ede6ff','#c6a5ff','#66d9d1']},
 {id:'peach',name:'暮樱',light:['#f8e6ec','#fffafb','#492338','#b42d61','#23767c'],dark:['#22121e','#3a1c2d','#ffe6f0','#ff94b9','#8edccd']},
 {id:'paper',name:'羊皮纸',light:['#f1e6cf','#fff9e9','#43311d','#9d451c','#1c6e73'],dark:['#211911','#33281c','#f5e8d2','#f3b16f','#80d9cf']},
 {id:'graphite',name:'石墨',light:['#e8e9eb','#fcfcfd','#252529','#414653','#007b87'],dark:['#101012','#202023','#ededee','#d1d5dc','#65c5d2']},
 {id:'aurora',name:'极光',light:['#d8f1f1','#f5fefe','#103539','#007572','#9751ba'],dark:['#06191f','#0f2a33','#d2f6fb','#39e9cb','#ec9cff']}
];

export function palette(id:string,dark:boolean){
 const scheme=schemes.find(item=>item.id===id)??schemes[0];
 return dark?scheme.dark:scheme.light;
}

export const defaults={
 theme:'light',scheme:'studio',accent:'',font:'default',scale:100,
 editorTheme:'auto',codeFont:codeFonts[0],codeSize:14,spacing:1.55,wrap:false,minimap:false
};
export type Preferences=typeof defaults;
export type Change=(patch:Partial<Preferences>)=>void;
const key='studio.appearance';
const system=window.matchMedia('(prefers-color-scheme: dark)');
const hex=/^#[0-9a-f]{6}$/i;

function read():Preferences{
 let stored:Partial<Preferences>={};
 try{
  stored=JSON.parse(localStorage.getItem(key)||'null')||{};
 }catch{ /* 无效的旧配置使用默认值 */ }
 const values={...defaults,theme:localStorage.getItem('studio.theme')||'light',
  editorTheme:localStorage.getItem('studio.ideTheme')||'auto',...stored};
 if(!Object.hasOwn(uiFonts,values.font))values.font='default';
 if(!codeFonts.includes(values.codeFont))values.codeFont=defaults.codeFont;
 if(!schemes.some(item=>item.id===values.scheme))values.scheme='studio';
 if(!hex.test(values.accent))values.accent='';
 if(!['light','dark','system'].includes(values.theme))values.theme='light';
 if(!['auto','light','dark'].includes(values.editorTheme))values.editorTheme='auto';
 if(![90,100,110,120].includes(values.scale))values.scale=100;
 if(!Number.isInteger(values.codeSize)||values.codeSize<11||values.codeSize>24)values.codeSize=14;
 if(![1.35,1.55,1.8].includes(values.spacing))values.spacing=defaults.spacing;
 return values;
}

export function editorOptions(p:Preferences){
 return {
  fontFamily:'"'+p.codeFont+'","Microsoft YaHei UI",monospace',
  fontSize:p.codeSize,lineHeight:Math.round(p.codeSize*p.spacing),
  wordWrap:p.wrap?'on' as const:'off' as const,minimap:{enabled:p.minimap}
 };
}

// 保持自选色的色相，为亮色底、暗色底和白字按钮分别调整明度。
function readableTone(color:string,dark:boolean){
 const rgb=[1,3,5].map(i=>parseInt(color.slice(i,i+2),16));
 for(let step=0;step<=20;step++){
  const channels=rgb.map(c=>Math.round(c+((dark?255:0)-c)*step/20));
  const [r,g,b]=channels.map(c=>c<=10?c/3294.6:((c/255+.055)/1.055)**2.4);
  const luminance=.2126*r+.7152*g+.0722*b;
  if(dark?luminance>=.43:luminance<=.15)return 'rgb('+channels.join(',')+')';
 }
 return dark?'white':'black';
}

export function applyAppearance(doc:Document,p:Preferences,dark:boolean){
 const root=doc.documentElement;
 root.dataset.theme=dark?'dark':'light';
 root.style.fontFamily=uiFonts[p.font as keyof typeof uiFonts][1];
 root.style.setProperty('--ui-scale',String(p.scale/100));
 root.style.setProperty('--code-font',editorOptions(p).fontFamily);
 root.style.setProperty('--code-size',p.codeSize+'px');
 const [bg,surface,text,primary,secondary]=palette(p.scheme,dark);
 const themed=p.scheme!=='studio';
 if(themed){
  root.dataset.scheme=p.scheme;
  root.style.setProperty('--bg',bg);
  root.style.setProperty('--surface',surface);
  root.style.setProperty('--text',text);
  root.style.setProperty('--teal',secondary);
 }else{
  delete root.dataset.scheme;
  for(const prop of ['--bg','--surface','--text','--teal'])root.style.removeProperty(prop);
 }
 if(p.accent||themed){
  root.dataset.accent=p.accent||primary;
  root.style.setProperty('--accent',p.accent?readableTone(p.accent,dark):primary);
  root.style.setProperty('--action',readableTone(p.accent||palette(p.scheme,false)[3],false));
  root.style.setProperty('--tint','color-mix(in srgb,var(--accent) 12%,var(--surface))');
 }else{
  delete root.dataset.accent;
  for(const prop of ['--accent','--action','--tint'])root.style.removeProperty(prop);
 }
}

export function useAppearance(){
 const [prefs,setPrefs]=useState(read);
 const [systemDark,setSystemDark]=useState(system.matches);
 const [saveError,setSaveError]=useState(false);
 const dark=prefs.theme==='system'?systemDark:prefs.theme==='dark';
 useLayoutEffect(()=>applyAppearance(document,prefs,dark),[prefs,dark]);
 useEffect(()=>{
  const syncSystem=()=>setSystemDark(system.matches);
  const syncWindow=(event:StorageEvent)=>{
   if(event.key===key){setPrefs(read());setSaveError(false);}
  };
  system.addEventListener('change',syncSystem);
  window.addEventListener('storage',syncWindow);
  return ()=>{
   system.removeEventListener('change',syncSystem);
   window.removeEventListener('storage',syncWindow);
  };
 },[]);
 function change(patch:Partial<Preferences>){
  const next={...prefs,...patch};
  setPrefs(next);
  try{
   localStorage.setItem(key,JSON.stringify(next));
   setSaveError(false);
  }catch{setSaveError(true);}
 }
 return {prefs,change,dark,saveError};
}
