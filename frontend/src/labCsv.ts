import type {Point} from './labStats';

type CsvRecord={
 cells:string[];
 line:number;
};

type Channel={
 name:string;
 unit:string;
 value?:number;
 low?:number;
 high?:number;
};

function csvRecords(text:string):CsvRecord[]{
 const records:CsvRecord[]=[];
 let cells:string[]=[];
 let field='';
 let quoted=false;
 let line=1;
 let rowLine=1;

 const finishRecord=()=>{
  records.push({cells:[...cells,field],line:rowLine});
  cells=[];
  field='';
  rowLine=line;
 };

 for(let i=0;i<text.length;i++){
  const character=text[i];
  if(quoted){
   if(character==='"'){
    if(text[i+1]==='"'){
     field+='"';
     i++;
    }else{
     quoted=false;
    }
   }else{
    if(character==='\n')line++;
    field+=character;
   }
   continue;
  }

  if(character==='"'){
   if(field.length)throw new Error(`CSV 第 ${line} 行第 ${cells.length+1} 列的引号位置无效。`);
   quoted=true;
  }else if(character===','){
   cells.push(field);
   field='';
  }else if(character==='\r'||character==='\n'){
   finishRecord();
   if(character==='\r'&&text[i+1]==='\n')i++;
   line++;
   rowLine=line;
  }else{
   field+=character;
  }
 }

 if(quoted)throw new Error(`CSV 第 ${rowLine} 行存在未闭合的引号。`);
 if(cells.length||field.length)finishRecord();
 return records;
}

function headerParts(header:string,index:number){
 const label=header.trim();
 if(!label)throw new Error(`CSV 表头第 ${index+1} 列为空。`);
 const open=label.lastIndexOf('[');
 if(open<1||!label.endsWith(']'))throw new Error(`CSV 表头“${label}”应写成“列名[单位]”。`);
 const name=label.slice(0,open).trim();
 const unit=label.slice(open+1,-1).trim();
 if(!name)throw new Error(`CSV 表头“${label}”缺少列名。`);
 if(!unit)throw new Error(`CSV 表头“${label}”缺少单位。`);
 return {name,unit};
}

function numberAt(cell:string,description:string,line:number){
 const text=cell.trim();
 if(!text)return null;
 const value=Number(text);
 if(!Number.isFinite(value))throw new Error(`CSV 第 ${line} 行的${description}不是有效数值。`);
 return value;
}

function validateInterval(value:number|null,low:number|null,high:number|null,description:string,line:number){
 if(low!==null&&high!==null&&low>high){
  throw new Error(`CSV 第 ${line} 行的${description}预测区间下界高于上界。`);
 }
 if(value!==null&&low!==null&&value<low){
  throw new Error(`CSV 第 ${line} 行的${description}数值低于预测区间下界。`);
 }
 if(value!==null&&high!==null&&value>high){
  throw new Error(`CSV 第 ${line} 行的${description}数值高于预测区间上界。`);
 }
}

export function parseLabCsv(text:string):{name:string;unit:string;points:Point[]}[]{
 const records=csvRecords(text.replace(/^\uFEFF/,''));
 const headerIndex=records.findIndex(record=>record.cells.some(cell=>cell.trim()));
 if(headerIndex<0)throw new Error('CSV 文件为空，未找到表头。');
 const header=records[headerIndex];
 const timeHeader=header.cells[0].trim().toLowerCase();
 if(timeHeader!=='time'&&timeHeader!=='time_ms'){
  throw new Error('CSV 首列表头必须为 time（秒）或 time_ms（毫秒）。');
 }
 if(header.cells.length<2)throw new Error('CSV 至少需要一列实验数据。');

 const channels=new Map<string,Channel>();
 for(let index=1;index<header.cells.length;index++){
  const {name,unit}=headerParts(header.cells[index],index);
  let key=name;
  let bound:'value'|'low'|'high'='value';
  if(name.endsWith('_low')){
   key=name.slice(0,-4);
   bound='low';
  }else if(name.endsWith('_high')){
   key=name.slice(0,-5);
   bound='high';
  }
  if(!key)throw new Error(`CSV 表头“${header.cells[index]}”缺少基础列名。`);
  const channel=channels.get(key)??{name:key,unit};
  if(channel.unit!==unit){
   throw new Error(`CSV 表头“${header.cells[index]}”的单位与 ${key}[${channel.unit}] 不一致。`);
  }
  if(channel[bound]!==undefined){
   throw new Error(`CSV 表头存在重复的 ${key}${bound==='value'?'':'_'+bound}[${unit}] 列。`);
  }
  channel[bound]=index;
  channels.set(key,channel);
 }

 for(const channel of channels.values()){
  if(channel.value===undefined)throw new Error(`CSV 表头缺少数据列 ${channel.name}[${channel.unit}]。`);
 }

 const byName=new Map([...channels].map(([key,channel])=>[key,{
  name:channel.name,
  unit:channel.unit,
  points:[] as Point[]
 }]));
 let previousTime=-Infinity;
 let rowCount=0;
 for(const record of records.slice(headerIndex+1)){
  if(!record.cells.some(cell=>cell.trim()))continue;
  if(record.cells.length!==header.cells.length){
   throw new Error(`CSV 第 ${record.line} 行有 ${record.cells.length} 列，但表头有 ${header.cells.length} 列。`);
  }
  const rawTime=numberAt(record.cells[0],'时间',record.line);
  if(rawTime===null)throw new Error(`CSV 第 ${record.line} 行缺少时间。`);
  const time=timeHeader==='time_ms'?rawTime/1000:rawTime;
  if(time<0)throw new Error(`CSV 第 ${record.line} 行的时间不能为负数。`);
  if(time<=previousTime)throw new Error(`CSV 第 ${record.line} 行的时间必须严格递增。`);
  previousTime=time;
  rowCount++;

  for(const [key,channel] of channels){
   const description=`${channel.name}[${channel.unit}] `;
   const value=numberAt(record.cells[channel.value!],description+'数值',record.line);
   const low=channel.low===undefined?null:numberAt(record.cells[channel.low],description+'下界',record.line);
   const high=channel.high===undefined?null:numberAt(record.cells[channel.high],description+'上界',record.line);
   validateInterval(value,low,high,description,record.line);
   const point:Point={time,value};
   if(low!==null)point.low=low;
   if(high!==null)point.high=high;
   byName.get(key)!.points.push(point);
  }
 }
 if(!rowCount)throw new Error('CSV 中没有实验数据行。');
 return [...byName.values()];
}

function csvField(value:string){
 return /[",\r\n]/.test(value)?'"'+value.replaceAll('"','""')+'"':value;
}

function csvNumber(value:number){
 return Object.is(value,-0)?'0':String(value);
}

export function seriesCsv(name:string,unit:string,points:Point[]):string{
 if(!name.trim()||name!==name.trim())throw new Error('导出曲线名称不能为空或包含首尾空格。');
 if(!unit.trim()||unit!==unit.trim())throw new Error('导出曲线单位不能为空或包含首尾空格。');
 if(name.endsWith('_low')||name.endsWith('_high')){
  throw new Error('导出曲线名称不能以 _low 或 _high 结尾。');
 }
 if(/[\r\n]/.test(name)||/[\r\n]/.test(unit))throw new Error('导出曲线名称和单位不能包含换行。');
 if(!points.length)throw new Error('没有可导出的实验数据。');

 const hasLow=points.some(point=>point.low!==undefined);
 const hasHigh=points.some(point=>point.high!==undefined);
 const rows=[
  ['time',`${name}[${unit}]`,...(hasLow||hasHigh?[`${name}_low[${unit}]`]:[]),...(hasLow||hasHigh?[`${name}_high[${unit}]`]:[])]
 ];
 let previousTime=-Infinity;
 for(const [index,point] of points.entries()){
  if(!Number.isFinite(point.time)||point.time<0||point.time<=previousTime){
   throw new Error(`第 ${index+1} 个数据点的时间必须为严格递增的非负秒数。`);
  }
  for(const [key,value] of [['数值',point.value],['下界',point.low],['上界',point.high]] as const){
   if(value!==undefined&&value!==null&&!Number.isFinite(value)){
    throw new Error(`第 ${index+1} 个数据点的${key}不是有效数值。`);
   }
  }
  validateInterval(point.value,point.low??null,point.high??null,`第 ${index+1} 个数据点的`,index+1);
  const row=[csvNumber(point.time),point.value===null?'':csvNumber(point.value)];
  if(hasLow||hasHigh){
   row.push(point.low===undefined?'':csvNumber(point.low));
   row.push(point.high===undefined?'':csvNumber(point.high));
  }
  rows.push(row);
  previousTime=point.time;
 }
 return rows.map(row=>row.map(csvField).join(',')).join('\n')+'\n';
}
