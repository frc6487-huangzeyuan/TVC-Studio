import * as THREE from 'three';
import type {OrbitControls} from 'three/addons/controls/OrbitControls.js';

export function modelDrag(canvas:HTMLCanvasElement,camera:THREE.Camera,controls:OrbitControls,
  scene:THREE.Scene,meshes:Record<string,THREE.Mesh>,activeRun:()=>string|undefined,
  feedback:(text:string)=>void){
  const ray=new THREE.Raycaster(),plane=new THREE.Plane();
  const local=new THREE.Vector3(),target=new THREE.Vector3();
  const line=new THREE.Line(new THREE.BufferGeometry().setFromPoints([local,target]),
    new THREE.LineBasicMaterial({color:0xffbd62,depthTest:false}));
  line.visible=false;
  line.renderOrder=12;
  scene.add(line);
  let pointer:number|undefined,run:string|undefined,ws:WebSocket|undefined;
  let startX=0,startY=0,changed=false,lastSent=0;

  function aim(e:PointerEvent){
    const rect=canvas.getBoundingClientRect();
    ray.setFromCamera(new THREE.Vector2(2*(e.clientX-rect.left)/rect.width-1,
      1-2*(e.clientY-rect.top)/rect.height),camera);
  }
  function pick(e:PointerEvent){
    if(!activeRun()||!meshes.rocket_body?.visible)return;
    aim(e);
    const hit=ray.intersectObjects(Object.values(meshes),false)[0];
    if(hit&&[meshes.rocket_body,meshes.azimuth_stage,meshes.thrust_unit].some(mesh=>mesh===hit.object))return hit;
  }
  function down(e:PointerEvent){
    if(!e.isPrimary||e.button!==0||pointer!==undefined)return;
    const hit=pick(e);
    if(!hit)return;
    e.stopImmediatePropagation();
    canvas.setPointerCapture(e.pointerId);
    pointer=e.pointerId;
    run=activeRun();
    controls.enabled=false;
    canvas.style.cursor='grabbing';
    startX=e.clientX;
    startY=e.clientY;
    // 抓取点固定在箭体局部坐标系，鼠标目标在经过抓取点的屏幕平行面上。
    meshes.rocket_body.worldToLocal(local.copy(hit.point));
    plane.setFromNormalAndCoplanarPoint(camera.getWorldDirection(new THREE.Vector3()),hit.point);
    target.copy(hit.point);
    const socket=new WebSocket(`${location.protocol==='https:'?'wss':'ws'}://${location.host}/api/simulation/drag/${run}`);
    ws=socket;
    socket.onclose=()=>{
      if(ws===socket){
        end();
        feedback('拖拽连接中断，请重新拖动');
      }
    };
  }
  function move(e:PointerEvent){
    if(pointer===undefined){
      if(!e.buttons)canvas.style.cursor=pick(e)?'grab':'';
      return;
    }
    if(pointer!==e.pointerId)return;
    if(!line.visible&&Math.hypot(e.clientX-startX,e.clientY-startY)<3)return;
    aim(e);
    if(!ray.ray.intersectPlane(plane,target))return;
    if(!line.visible)feedback('拖动中 · 松手撤力');
    line.visible=changed=true;
    send();
  }
  function send(){
    if(ws?.readyState!==WebSocket.OPEN||!line.visible)return;
    const now=performance.now();
    if(now-lastSent<(changed?12:100))return;
    ws.send(JSON.stringify({local:local.toArray(),target:target.toArray()}));
    lastSent=now;
    changed=false;
  }
  function end(e?:PointerEvent){
    if(pointer===undefined||(e&&pointer!==e.pointerId))return;
    const id=pointer;
    pointer=undefined;
    ws?.close();
    ws=undefined;
    controls.enabled=true;
    canvas.style.cursor='';
    if(canvas.hasPointerCapture(id))canvas.releasePointerCapture(id);
    line.visible=false;
    feedback('');
  }
  const events=new AbortController();
  const options={capture:true,signal:events.signal};
  canvas.addEventListener('pointerdown',down,options);
  canvas.addEventListener('pointermove',move,options);
  canvas.addEventListener('pointerup',end,options);
  canvas.addEventListener('pointercancel',end,options);
  canvas.addEventListener('lostpointercapture',end,options);
  window.addEventListener('blur',()=>end(),{signal:events.signal});
  return {
    update(){
      if(pointer===undefined)return;
      if(activeRun()!==run)return end();
      if(!line.visible)return;
      send();
      const grip=meshes.rocket_body.localToWorld(local.clone());
      line.geometry.setFromPoints([grip,target]);
      line.geometry.computeBoundingSphere();
    },
    dispose(){
      events.abort();
      end();
      line.geometry.dispose();
      line.material.dispose();
      scene.remove(line);
    }
  };
}
