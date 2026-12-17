import {useMemo,useRef,useState,type CSSProperties} from 'react';
import {
 Area,
 CartesianGrid,
 ComposedChart,
 Line,
 LineChart,
 ReferenceLine,
 ResponsiveContainer,
 Scatter,
 ScatterChart,
 Tooltip,
 XAxis,
 YAxis,
} from 'recharts';

type LabPair={
 time:number;
 predicted:number;
 observed:number;
 residual:number;
 device?:number;
 deviceResidual?:number;
 low?:number;
 high?:number;
};

type View='comparison'|'residual'|'agreement';

type ChartRow=LabPair&{
 interval:[number,number]|null;
 average:number;
 difference:number;
};

const chartHeight=320;
const axisColor='var(--muted)';
const tooltipStyle:CSSProperties={
 background:'var(--surface)',
 border:'1px solid var(--line)',
 borderRadius:8,
 color:'var(--muted)',
 fontSize:11,
};

const views:{id:View;label:string}[]=[
 {id:'comparison',label:'曲线对照'},
 {id:'residual',label:'残差曲线'},
 {id:'agreement',label:'一致性'},
];

function numberText(value:number){
 return Number.isFinite(value)?value.toFixed(3):'—';
}

function tickText(value:number){
 if(Math.abs(value)>=1000||(value!==0&&Math.abs(value)<0.01))return value.toExponential(1);
 return Number(value.toFixed(2)).toString();
}

function mean(values:number[]){
 return values.reduce((sum,value)=>sum+value,0)/values.length;
}

function sampleDeviation(values:number[],center:number){
 if(values.length<2)return null;
 const variance=values.reduce((sum,value)=>sum+(value-center)**2,0)/(values.length-1);
 return Math.sqrt(variance);
}

function replaceCssVariables(value:string,styles:CSSStyleDeclaration){
 return value.replace(/var\(\s*(--[\w-]+)(?:\s*,\s*([^)]*))?\)/g,(_match,name,fallback?:string)=>{
  return styles.getPropertyValue(name).trim()||fallback?.trim()||'transparent';
 });
}

export default function LabChart({pairs,unit}:{pairs:LabPair[];unit:string}){
 const [view,setView]=useState<View>('comparison');
 const chartRef=useRef<HTMLDivElement>(null);
 const rows=useMemo<ChartRow[]>(()=>pairs
  .filter(pair=>Number.isFinite(pair.time)&&Number.isFinite(pair.predicted)&&Number.isFinite(pair.observed)&&Number.isFinite(pair.residual))
  .map(pair=>{
   const hasInterval=Number.isFinite(pair.low)&&Number.isFinite(pair.high);
   const lo=hasInterval?Math.min(pair.low!,pair.high!):null;
   const hi=hasInterval?Math.max(pair.low!,pair.high!):null;
   return {
    ...pair,
    interval:lo===null||hi===null?null:[lo,hi] as [number,number],
    average:(pair.predicted+pair.observed)/2,
    difference:pair.residual,
   };
  })
  .sort((a,b)=>a.time-b.time),[pairs]);

 const statistics=useMemo(()=>{
  if(rows.length===0)return null;
  const differences=rows.map(row=>row.difference);
  const bias=mean(differences);
  const deviation=sampleDeviation(differences,bias);
  return {
   bias,
   lower:deviation===null?null:bias-1.96*deviation,
   upper:deviation===null?null:bias+1.96*deviation,
   deviation,
  };
 },[rows]);

 const hasInterval=rows.some(row=>row.interval);
 const hasData=rows.length>0;
 const triple=rows.some(row=>row.device!==undefined);

 function exportSvg(){
  const host=chartRef.current;
  const source=host?.querySelector('svg');
  if(!host||!source)return;

  const clone=source.cloneNode(true) as SVGSVGElement;
  const rect=host.getBoundingClientRect();
  clone.setAttribute('xmlns','http://www.w3.org/2000/svg');
  clone.setAttribute('width',String(Math.max(1,rect.width)));
  clone.setAttribute('height',String(Math.max(1,rect.height)));

  const styles=getComputedStyle(host);
  const nodes=[clone,...Array.from(clone.querySelectorAll<SVGElement>('*'))];
  for(const node of nodes){
   for(const attribute of ['fill','stroke','color','stop-color','flood-color']){
    const value=node.getAttribute(attribute);
    if(value?.includes('var('))node.setAttribute(attribute,replaceCssVariables(value,styles));
   }
   const inlineStyle=node.getAttribute('style');
   if(inlineStyle?.includes('var('))node.setAttribute('style',replaceCssVariables(inlineStyle,styles));
  }

  const background=document.createElementNS('http://www.w3.org/2000/svg','rect');
  background.setAttribute('width','100%');
  background.setAttribute('height','100%');
  background.setAttribute('fill',styles.getPropertyValue('--surface').trim()||'#fff');
  clone.insertBefore(background,clone.firstChild);

  const xmlns='http://www.w3.org/2000/svg';
  const style=document.createElementNS(xmlns,'style');
  style.textContent='text{font-family:Inter,"Segoe UI",sans-serif}';
  clone.insertBefore(style,background.nextSibling);

  const content=new XMLSerializer().serializeToString(clone);
  const blob=new Blob([`<?xml version="1.0" encoding="UTF-8"?>\n${content}`],{type:'image/svg+xml;charset=utf-8'});
  const link=document.createElement('a');
  link.download=`digital-twin-${view}.svg`;
  link.href=URL.createObjectURL(blob);
  document.body.appendChild(link);
  link.click();
  link.remove();
  setTimeout(()=>URL.revokeObjectURL(link.href),1000);
 }

 const commonAxes=<>
  <CartesianGrid stroke="var(--line)" strokeDasharray="3 6" vertical={false}/>
  <XAxis
   dataKey="time"
   type="number"
   domain={['dataMin','dataMax']}
   tick={{fill:axisColor,fontSize:10}}
   tickFormatter={value=>`${tickText(value)} s`}
   axisLine={false}
   tickLine={false}
   minTickGap={48}
  />
  <YAxis
   tick={{fill:axisColor,fontSize:10}}
   tickFormatter={value=>`${tickText(value)}${unit}`}
   axisLine={false}
   tickLine={false}
   width={62}
  />
  <Tooltip
   contentStyle={tooltipStyle}
   labelStyle={{color:'var(--muted)'}}
   itemStyle={{color:'var(--muted)'}}
   formatter={value=>`${numberText(Number(value))}${unit}`}
   labelFormatter={value=>`时间 ${numberText(Number(value))} s`}
  />
 </>;

 return <div style={{width:'100%',minWidth:0}}>
  <div style={toolbarStyle}>
   <div role="group" aria-label="图表类型" style={{display:'flex',gap:4,flexWrap:'wrap'}}>
    {views.map(item=><button
     key={item.id}
     type="button"
     aria-pressed={view===item.id}
     onClick={()=>setView(item.id)}
     style={viewButtonStyle(view===item.id)}
    >{item.label}</button>)}
   </div>
   <button type="button" onClick={exportSvg} disabled={!hasData} style={exportButtonStyle(!hasData)}>导出 SVG</button>
  </div>

  {!hasData?<div style={emptyStyle}>暂无可用的成对观测数据</div>:<div ref={chartRef} style={canvasStyle}>
   {view==='comparison'&&<ResponsiveContainer width="100%" height="100%">
    <ComposedChart data={rows} margin={{top:16,right:18,left:0,bottom:2}}>
     {commonAxes}
     {hasInterval&&<Area
      type="linear"
      dataKey="interval"
      name="预测区间"
      stroke="none"
      fill="var(--accent)"
      fillOpacity={0.12}
      tooltipType="none"
      isAnimationActive={false}
     />}
     <Line
      type="linear"
      dataKey="predicted"
      name="数字孪生预测"
      stroke="var(--accent)"
      strokeWidth={2}
      dot={rows.length===1}
      isAnimationActive={false}
     />
     <Line
      type="linear"
      dataKey="observed"
      name={triple?'外部参考':'实测参考'}
      stroke="var(--teal)"
      strokeWidth={1.8}
      strokeDasharray="5 4"
      dot={rows.length===1}
      isAnimationActive={false}
     />
     {triple&&<Line dataKey="device" name="设备观测" stroke="#d58226" strokeWidth={1.6} dot={rows.length===1} isAnimationActive={false}/>}
    </ComposedChart>
   </ResponsiveContainer>}

   {view==='residual'&&<ResponsiveContainer width="100%" height="100%">
    <LineChart data={rows} margin={{top:16,right:18,left:0,bottom:2}}>
     {commonAxes}
     <ReferenceLine y={0} stroke="var(--muted)" strokeDasharray="4 4"/>
     <Line
      type="linear"
      dataKey="residual"
      name={triple?'模型残差':'残差'}
      stroke="var(--accent)"
      strokeWidth={1.8}
      dot={rows.length===1}
      isAnimationActive={false}
     />
     {triple&&<Line dataKey="deviceResidual" name="设备残差" stroke="#d58226" strokeWidth={1.6} dot={rows.length===1} isAnimationActive={false}/>}
    </LineChart>
   </ResponsiveContainer>}

   {view==='agreement'&&<ResponsiveContainer width="100%" height="100%">
    <ScatterChart margin={{top:16,right:18,left:0,bottom:16}}>
     <CartesianGrid stroke="var(--line)" strokeDasharray="3 6"/>
     <XAxis
      dataKey="average"
      type="number"
      name="均值"
      tick={{fill:axisColor,fontSize:10}}
      tickFormatter={tickText}
      axisLine={false}
      tickLine={false}
      label={{value:`均值 / ${unit}`,position:'insideBottom',offset:-10,fill:axisColor,fontSize:10}}
     />
     <YAxis
      dataKey="difference"
      type="number"
      name="差值"
      tick={{fill:axisColor,fontSize:10}}
      tickFormatter={tickText}
      axisLine={false}
      tickLine={false}
      width={62}
      label={{value:`差值 / ${unit}`,angle:-90,position:'insideLeft',fill:axisColor,fontSize:10}}
     />
     <Tooltip
      cursor={{strokeDasharray:'3 3',stroke:'var(--line)'}}
      contentStyle={tooltipStyle}
      formatter={(value,name)=>[`${numberText(Number(value))}${unit}`,name]}
     />
     {statistics&&<>
      <ReferenceLine y={statistics.bias} stroke="var(--accent)" strokeDasharray="5 4" label={{value:'偏差',position:'insideTopRight',fill:'var(--accent)',fontSize:10}}/>
      {statistics.lower!==null&&<ReferenceLine y={statistics.lower} stroke="var(--teal)" strokeDasharray="3 5" label={{value:'-1.96 SD',position:'insideBottomRight',fill:'var(--teal)',fontSize:10}}/>}
      {statistics.upper!==null&&<ReferenceLine y={statistics.upper} stroke="var(--teal)" strokeDasharray="3 5" label={{value:'+1.96 SD',position:'insideTopRight',fill:'var(--teal)',fontSize:10}}/>}
     </>}
     <Scatter
      name="成对观测"
      data={rows}
      fill="var(--accent)"
      fillOpacity={0.72}
      stroke="var(--surface)"
      isAnimationActive={false}
     />
    </ScatterChart>
   </ResponsiveContainer>}
  </div>}

  {view==='agreement'&&statistics&&<div style={summaryStyle}>
   <span>样本 {rows.length}</span>
   <span>平均偏差 {numberText(statistics.bias)} {unit}</span>
   <span>{statistics.deviation===null?'至少需要 2 个点计算一致性界限':`95% 界限 ${numberText(statistics.lower!)} 至 ${numberText(statistics.upper!)} ${unit}`}</span>
  </div>}

  {view==='comparison'&&hasData&&<div style={legendStyle}>
   <span><i style={legendLineStyle('var(--accent)')}/>数字孪生预测</span>
   <span><i style={legendLineStyle('var(--teal)')}/>{triple?'外部参考':'实测参考'}</span>
   {triple&&<span><i style={legendLineStyle('#d58226')}/>设备观测</span>}
   {hasInterval&&<span><i style={legendBandStyle}/>预测区间</span>}
  </div>}
 </div>;
}

const toolbarStyle:CSSProperties={
 display:'flex',
 alignItems:'center',
 justifyContent:'space-between',
 gap:12,
 flexWrap:'wrap',
 marginBottom:8,
};

const canvasStyle:CSSProperties={
 width:'100%',
 height:chartHeight,
 minWidth:0,
 background:'var(--surface)',
 overflow:'hidden',
};

const emptyStyle:CSSProperties={
 height:chartHeight,
 display:'grid',
 placeItems:'center',
 color:'var(--muted)',
 background:'var(--surface)',
 fontSize:12,
};

const summaryStyle:CSSProperties={
 display:'flex',
 gap:'8px 18px',
 flexWrap:'wrap',
 paddingTop:8,
 color:'var(--muted)',
 fontSize:11,
};

const legendStyle:CSSProperties={
 display:'flex',
 gap:'8px 16px',
 flexWrap:'wrap',
 paddingTop:7,
 color:'var(--muted)',
 fontSize:11,
};

function viewButtonStyle(active:boolean):CSSProperties{
 return {
  border:`1px solid ${active?'var(--accent)':'var(--line)'}`,
  borderRadius:6,
  padding:'5px 9px',
  background:active?'var(--accent)':'transparent',
  color:active?'var(--surface)':'var(--muted)',
  font:'inherit',
  fontSize:11,
  cursor:'pointer',
 };
}

function exportButtonStyle(disabled:boolean):CSSProperties{
 return {
  border:'1px solid var(--line)',
  borderRadius:6,
  padding:'5px 9px',
  background:'transparent',
  color:disabled?'var(--line)':'var(--muted)',
  font:'inherit',
  fontSize:11,
  cursor:disabled?'default':'pointer',
 };
}

function legendLineStyle(color:string):CSSProperties{
 return {
  display:'inline-block',
  width:14,
  height:2,
  marginRight:5,
  verticalAlign:'middle',
  background:color,
 };
}

const legendBandStyle:CSSProperties={
 display:'inline-block',
 width:14,
 height:7,
 marginRight:5,
 verticalAlign:'middle',
 background:'color-mix(in srgb,var(--accent) 16%,transparent)',
 borderTop:'1px solid var(--accent)',
 borderBottom:'1px solid var(--accent)',
};
