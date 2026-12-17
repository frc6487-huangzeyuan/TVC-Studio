// 测试 Studio 自有引擎；无串口、无真实设备、无执行器输出。
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import {webcrypto} from 'node:crypto';
import * as protocol from '../app/device_console/protocol.mjs';
const code=readFileSync(new URL('../app/device_console/native-control.mjs',import.meta.url),'utf8')
 .replace(/^import .*;\r?\n/gm,'').replace(/^export (?=(?:async )?function)/gm,'').replace(/^export \{[^}]+\};?\s*$/gm,'');

function harness(mode='serial'){
 let clock=10000,angle=0,source=2,supported=true,output=false,saved=false,tickHook=()=>{};
 const commands=[],events=[],fields=new Map();
 const template=new protocol.DemoDevice().telemetry();
 let context;
 function packet(){
  const p=structuredClone(template);Object.assign(p,{session:'mount-test',boot:'mount-boot',epoch:saved?2:0,t_us:clock*1000,operating_mode:'ATTITUDE',calibrating:false,fault:saved?'MOUNT_REZERO_REQUIRED':'MOUNT_REFERENCE_REQUIRED'});
  Object.assign(p.control,{source_id:source,mount_method:supported?'TWO_POSE':undefined,mount_reference_ready:saved});
  const a=[-Math.sin(angle*Math.PI/180),0,Math.cos(angle*Math.PI/180)];
  p.control_imu={...p.control_imu,source_id:source,source:source===2?'LOCAL_I2C_IMU2':'LOCAL_I2C_IMU1',address:source===2?0x69:0x68,a,g:[0,0,0],valid:true,sample_t_us:p.t_us-500};
  p.imus[0].sample_t_us=p.t_us-500;p.imu2.sample_t_us=p.t_us-500;
  p.outputs.servo_enabled=output;p.outputs.esc_armed=false;p.outputs.esc_arming=false;
  return p;
 }
 const deliver=()=>{context.p=packet();vm.runInContext('acceptPacket(p)',context);};
 function send(text){
  const p=protocol.decodeFrame(text.trimEnd());commands.push(p);
  if(p.cmd==='mount_config')saved=true;
  context.ack={v:10,type:'ack',session:'mount-test',boot:'mount-boot',request_seq:p.seq,seq:p.seq+1,ok:true,epoch:2};
  vm.runInContext('acceptPacket(ack)',context);deliver();
 }
 context=vm.createContext({...protocol,crypto:webcrypto,console,TextEncoder,TextDecoder,performance:{now:()=>clock},
  WebSocket:{OPEN:1},document:{hidden:false,getElementById(id){if(!fields.has(id))fields.set(id,{value:0,checked:false});return fields.get(id);}},
  window:{dispatchEvent(e){events.push(e);}},CustomEvent:class{constructor(type,{detail}){this.type=type;this.detail=detail;}},
  setTimeout(fn,ms){return setTimeout(()=>{if(ms===50){clock+=50;tickHook();deliver();}fn();},ms===50?1:ms);},clearTimeout,
 });
 vm.runInContext(code,context);
 context.send=send;
 vm.runInContext(`S.mode='${mode}';S.session='mount-test';S.boot='mount-boot';S.faultShown='MOUNT_REFERENCE_REQUIRED';S.writer={write:async b=>send(new TextDecoder().decode(b))};S.ws={readyState:1,send};`,context);
 deliver();
 return {context,commands,events,deliver,pose(v){angle=v;deliver();},source(v){source=v;deliver();},capability(v){supported=v;deliver();},output(v){output=v;deliver();},tick(fn){tickHook=fn;},run(s){return vm.runInContext(s,context);}};
}
for(const transport of ['serial','wifi']){
 const h=harness(transport);
 await h.run('captureMount(false)');
 assert.equal(h.commands.length,0,'first pose never sends a control command');
 assert.equal(h.run('!!mountPose'),true);
 h.pose(20);await h.run('captureMount(true)');
 assert.deepEqual(h.commands.map(p=>p.cmd),['mount_config']);
 assert.equal(h.commands[0].source_id,2);assert.equal(h.commands[0].upright.length,3);
 assert.equal(h.run('!!mountPose'),false);
 assert.match(h.events.filter(e=>e.type==='tvc-native-state').at(-1).detail.mountProgress,/默认主 IMU 已保存/);
 assert(h.events.some(e=>e.type==='tvc-native-telemetry'&&e.detail.transport===(transport==='serial'?'usb':'wifi')));
 console.log('PASS '+transport+' two-pose save, CRC framing, telemetry confirmation and output isolation');
}
{
 const h=harness();await assert.rejects(h.run('captureMount(true)'),/先采集/);
 h.capability(false);await assert.rejects(h.run('captureMount(false)'),/不支持/);assert.equal(h.commands.length,0);
}
{
 const h=harness();h.output(true);await assert.rejects(h.run('captureMount(false)'),/停止/);assert.equal(h.commands.length,0);
}
{
 const h=harness();await h.run('captureMount(false)');h.pose(1);
 await assert.rejects(h.run('captureMount(true)'),/8～30/);assert.equal(h.commands.length,0);
 h.source(1);await assert.rejects(h.run('captureMount(true)'),/先采集/);
}
{
 const h=harness();let ticks=0;h.tick(()=>{if(++ticks===3)h.context.document.hidden=true;});
 await assert.rejects(h.run('captureMount(false)'),/取消/);assert.equal(h.commands.length,0);
}
console.log('PASS old firmware, active outputs, wrong angle, source change and hidden-page cancellation (no hardware)');
