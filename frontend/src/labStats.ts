export type Point={time:number;value:number|null;low?:number;high?:number};

type Candidate={time:number;value:number;low?:number;high?:number;order:number};

function finite(value:unknown):value is number{
 return typeof value==='number'&&Number.isFinite(value);
}

function candidates(points:Point[]){
 const rows:Candidate[]=[];
 for(const [order,point] of points.entries()){
  if(finite(point?.time)&&finite(point.value)){
   rows.push({time:point.time,value:point.value,low:point.low,high:point.high,order});
  }
 }
 return rows.sort((a,b)=>a.time-b.time||a.order-b.order);
}

// 参考时钟按顺序前进，配对后跳过已用帧，保证匹配不会倒序。
function nearestAvailable(rows:Candidate[],target:number,tolerance:number,first:number){
 let lo=first,hi=rows.length;
 while(lo<hi){
  const mid=Math.floor((lo+hi)/2);
  if(rows[mid].time<target)lo=mid+1;
  else hi=mid;
 }
 if(lo>first&&(lo===rows.length||target-rows[lo-1].time<=rows[lo].time-target))lo--;
 return rows[lo]&&Math.abs(rows[lo].time-target)<=tolerance+1e-9?lo:-1;
}

export function compareSeries(
 prediction:Point[],
 reference:Point[],
 delayMs:number,
 toleranceMs:number,
 device?:Point[],
 deviceDelayMs=0,
 bound=0
){
 // 两路各自与参考时钟一对一配对，再取相同参考时刻。
 const samples=device?new Map(compareSeries(device,reference,deviceDelayMs,toleranceMs).pairs.map(p=>[p.time,p.predicted])):null;
 let sensorSquares=0,modelSensorSquares=0,lowerSquares=0,upperSquares=0;
 const rows=candidates(prediction);
 const delay=finite(delayMs)?delayMs/1000:0;
 const tolerance=finite(toleranceMs)?Math.max(0,toleranceMs)/1000:0;
 let first=0;
 const pairs:{
  time:number;predicted:number;observed:number;residual:number;device?:number;deviceResidual?:number;low?:number;high?:number;
 }[]=[];
 let squares=0,absolute=0,signed=0,peak=0,intervalCount=0,intervalHits=0;
 let previousTime=-Infinity;
 for(const point of reference){
  if(!finite(point?.time)||point.time<=previousTime)continue;
  previousTime=point.time;
  if(!finite(point.value))continue;
  const target=point.time-delay;
  if(!rows.length||!finite(target)||target<rows[0].time-1e-9||target>rows[rows.length-1].time+1e-9)continue;
  const index=nearestAvailable(rows,target,tolerance,first);
  if(index<0)continue;
  first=index+1;
  const sensor=samples?.get(point.time);
  if(samples&&sensor===undefined)continue;
  const predicted=rows[index];
  const residual=predicted.value-point.value;
  if(sensor!==undefined){
   sensorSquares+=(sensor-point.value)**2;
   modelSensorSquares+=(predicted.value-sensor)**2;
  }
  lowerSquares+=Math.max(0,Math.abs(residual)-bound)**2;
  upperSquares+=(Math.abs(residual)+bound)**2;
  const low=predicted.low,high=predicted.high;
  const validInterval=finite(low)&&finite(high)&&low<=high;
  pairs.push({
   time:point.time,
   predicted:predicted.value,
   observed:point.value,
   residual,
   ...(sensor===undefined?{}:{device:sensor,deviceResidual:sensor-point.value}),
   ...(validInterval?{low,high}:{})
  });
  squares+=residual*residual;
  absolute+=Math.abs(residual);
  signed+=residual;
  peak=Math.max(peak,Math.abs(residual));
  if(validInterval){
   intervalCount++;
   if(point.value>=low&&point.value<=high)intervalHits++;
  }
 }
 const count=pairs.length;
 return {
  pairs,
  deviceRmse:count&&device?Math.sqrt(sensorSquares/count):null,
  modelDeviceRmse:count&&device?Math.sqrt(modelSensorSquares/count):null,
  lower:count?Math.sqrt(lowerSquares/count):null,
  upper:count?Math.sqrt(upperSquares/count):null,
  rmse:count?Math.sqrt(squares/count):null,
  mae:count?absolute/count:null,
  bias:count?signed/count:null,
  peak:count?peak:null,
  coverage:reference.length?Math.min(1,count/reference.length):0,
  intervalCoverage:intervalCount?intervalHits/intervalCount:null,
  intervalCount
 };
}

function random(seed:number){
 return()=>{
  seed|=0;
  seed=seed+0x6D2B79F5|0;
  let value=Math.imul(seed^seed>>>15,1|seed);
  value=value+Math.imul(value^value>>>7,61|value)^value;
  return((value^value>>>14)>>>0)/4294967296;
 };
}

function percentile(sorted:number[],fraction:number){
 const position=(sorted.length-1)*fraction;
 const lower=Math.floor(position),upper=Math.ceil(position);
 if(lower===upper)return sorted[lower];
 return sorted[lower]+(sorted[upper]-sorted[lower])*(position-lower);
}

export function bootstrapMean(values:number[]){
 const valid=values.filter(finite);
 if(valid.length<3)return null;
 const mean=valid.reduce((sum,value)=>sum+value,0)/valid.length;
 const next=random(0x54564331);
 const estimates:number[]=[];
 const resamples=2000;
 for(let sample=0;sample<resamples;sample++){
  let sum=0;
  for(let i=0;i<valid.length;i++)sum+=valid[Math.floor(next()*valid.length)];
  estimates.push(sum/valid.length);
 }
 estimates.sort((a,b)=>a-b);
 return {mean,lower:percentile(estimates,.025),upper:percentile(estimates,.975)};
}
