import {useState,type RefObject,type CSSProperties} from 'react';
import {Check,Code2,Monitor,Moon,Palette,Pipette,RotateCcw,Sun,X} from 'lucide-react';
import {codeFonts,colors,defaults,editorOptions,uiFonts,schemes,palette,type Preferences,type Change} from './appearance';

type Props={
 dialog:RefObject<HTMLDialogElement|null>;prefs:Preferences;change:Change;dark:boolean;saveError:boolean
};

const modes=[
 {id:'light',label:'浅色',Icon:Sun},
 {id:'dark',label:'深色',Icon:Moon},
 {id:'system',label:'跟随系统',Icon:Monitor}
];

export default function Settings({dialog,prefs,change,dark,saveError}:Props){
 const [editor,setEditor]=useState(false);
 const custom=!colors.some(([,value])=>prefs.accent===value);
 const [,,,primary,secondary]=palette(prefs.scheme,dark);
 const codeDark=prefs.editorTheme==='auto'?dark:prefs.editorTheme==='dark';
 const {fontFamily,fontSize,lineHeight}=editorOptions(prefs);
 const reset=()=>{
  if(editor){
   const {editorTheme,codeFont,codeSize,spacing,wrap,minimap}=defaults;
   change({editorTheme,codeFont,codeSize,spacing,wrap,minimap});
  }else{
   const {theme,scheme,accent,font,scale}=defaults;
   change({theme,scheme,accent,font,scale});
  }
 };
 return <dialog className="preferences" ref={dialog} aria-label="设置" onClick={event=>{
  if(event.target===event.currentTarget)dialog.current?.close();
 }}>
  <div className="pref-body">
   <div className="pref-title">
    <h2>设置</h2>
    <button aria-label="关闭设置" onClick={()=>dialog.current?.close()}><X size={18}/></button>
   </div>
   <div className="pref-tabs">
    <button aria-pressed={!editor} onClick={()=>setEditor(false)}><Palette size={16}/>界面外观</button>
    <button aria-pressed={editor} onClick={()=>setEditor(true)}><Code2 size={17}/>代码编辑器</button>
   </div>
   {!editor?<div className="pref-content">
    <div className="pref-options pref-modes">
     {modes.map(({id,label,Icon})=>
      <button key={id} aria-pressed={id===prefs.theme} onClick={()=>change({theme:id})}>
       <Icon size={15}/>{label}
      </button>)}
    </div>
    <div className="pref-palettes" role="group" aria-label="配色主题">
     {schemes.map(({id,name})=>{
      const [bg,surface,text,accent,other]=palette(id,dark);
      const preview={'--demo-bg':bg,'--demo-panel':surface,'--demo-ink':text,
       '--demo-accent':accent,'--demo-other':other} as CSSProperties;
      return <button key={id} aria-pressed={prefs.scheme===id} onClick={()=>{if(id!==prefs.scheme)change({scheme:id,accent:''});}}>
       <span className="pref-demo" aria-hidden="true" style={preview}><i/><i/><i/><i/></span>
       <span>{name}{prefs.scheme===id&&<Check size={14}/>}</span>
      </button>;
     })}
    </div>
    <div className="pref-row">
     <span>主题色</span>
     <div className="swatches">
      {colors.map(([label,color])=>
       <button key={label} aria-label={label} title={label} aria-pressed={prefs.accent===color}
        style={{background:color||'linear-gradient(135deg,'+primary+' 50%,'+secondary+' 50%)'}}
        onClick={()=>change({accent:color})}>
        {prefs.accent===color&&<Check size={15} strokeWidth={3}/>}
       </button>)}
      <label title="自定义主题色" className={custom?'custom':''} style={{background:custom?prefs.accent:undefined}}>
       <Pipette size={15}/><input aria-label="自定义主题色" type="color" value={prefs.accent||primary}
        onChange={e=>change({accent:e.target.value})}/>
      </label>
     </div>
    </div>
    <label className="pref-row">界面字体
     <select value={prefs.font} onChange={e=>change({font:e.target.value})}>
      {Object.entries(uiFonts).map(([id,[name]])=><option key={id} value={id}>{name}</option>)}
     </select>
    </label>
    <div className="pref-row">
     <span>界面字号</span>
     <div className="pref-options">{[90,100,110,120].map(scale=>
      <button key={scale} aria-pressed={scale===prefs.scale} onClick={()=>change({scale})}>{scale}%</button>)}</div>
    </div>
    <div className="pref-sample"><strong>仿真实验台</strong><span>TVC Studio · 0123456789</span></div>
   </div>:<div className="pref-content">
    <pre className="pref-code" data-dark={codeDark} data-follow={prefs.editorTheme==='auto'} style={{fontFamily,fontSize,lineHeight:lineHeight+'px'}}>
     <span>const double</span> time = <b>0.02</b>;{'\n'}<i>// 采样时间（秒）</i>
    </pre>
    <label className="pref-row">编辑器主题
     <select value={prefs.editorTheme} onChange={e=>change({editorTheme:e.target.value})}>
      <option value="auto">跟随工作台</option><option value="light">浅色</option><option value="dark">深色</option>
     </select>
    </label>
    <label className="pref-row">代码字体
     <select value={prefs.codeFont} onChange={e=>change({codeFont:e.target.value})}>
      {codeFonts.map(font=><option key={font}>{font}</option>)}
     </select>
    </label>
    <label className="pref-row">代码字号
     <span className="pref-slider"><input type="range" min="11" max="24" value={prefs.codeSize}
      aria-label="代码字号" onChange={e=>change({codeSize:e.target.valueAsNumber})}/>{prefs.codeSize} px</span>
    </label>
    <div className="pref-row"><span>行距</span><div className="pref-options">
     {[1.35,1.55,1.8].map((spacing,i)=><button key={spacing} aria-pressed={prefs.spacing===spacing}
      onClick={()=>change({spacing})}>{['紧凑','标准','宽松'][i]}</button>)}
    </div></div>
    <div className="pref-checks">
     <label><input type="checkbox" checked={prefs.wrap} onChange={e=>change({wrap:e.target.checked})}/>自动换行</label>
     <label><input type="checkbox" checked={prefs.minimap} onChange={e=>change({minimap:e.target.checked})}/>代码缩略图</label>
    </div>
   </div>}
   <div className="pref-footer">
    <button onClick={reset} title="恢复当前页默认设置"><RotateCcw size={14}/>恢复本页默认</button>
    {saveError&&<span role="alert">本地保存失败</span>}
    <button className="button primary" onClick={()=>dialog.current?.close()}>完成</button>
   </div>
  </div>
 </dialog>;
}
