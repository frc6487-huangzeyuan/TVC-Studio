import {useEffect,useRef,useState} from 'react';
import {modelDrag} from './modelDrag';
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import {RotateCcw,Box,Grid2X2,LoaderCircle,Maximize,Minimize} from 'lucide-react';
import type {Frame,Pose,BodyPreview,Triple} from './types';

const colors:Record<string,number>={base:0x9cabb8,outer_frame:0x788999,rocket_body:0x249eaa,azimuth_stage:0x29323c,thrust_unit:0xc27d50};
type Overlay={body:BodyPreview;totalCom:Triple;showInertia:boolean};
type DeviceStatus={text:string;live:boolean};
export default function Scene({frame,overlay,deviceStatus,interactive}:{interactive?:boolean;frame:(Pick<Frame,'pose'|'thrust'>&Partial<Frame>)|null;overlay?:Overlay;deviceStatus?:DeviceStatus}){
  const host=useRef<HTMLDivElement>(null),latest=useRef(frame),reset=useRef(()=>{}),gridToggle=useRef(()=>{}),wireToggle=useRef(()=>{});
  const [loading,setLoading]=useState(true),[error,setError]=useState(''),[grid,setGrid]=useState(true),[wire,setWire]=useState(false);
  const container=useRef<HTMLDivElement>(null);
  const [fullscreen,setFullscreen]=useState(false);
  const [viewError,setViewError]=useState('');
  const changeView=useRef((view:string)=>{});
  useEffect(()=>{
    const owner=container.current!.ownerDocument;
    const sync=()=>setFullscreen(owner.fullscreenElement===container.current);
    owner.addEventListener('fullscreenchange',sync);
    return ()=>owner.removeEventListener('fullscreenchange',sync);
  },[]);
  async function toggleFullscreen(){
    setViewError('');
    try{
      if(fullscreen) await container.current?.ownerDocument.exitFullscreen();
      else await container.current?.requestFullscreen();
    }catch{
      setViewError('当前窗口无法切换全屏');
    }
  }
  const [dragText,setDragText]=useState('');
  const run=interactive&&frame?.status&&['running','paused'].includes(frame.status)?frame.run_id:undefined;
  const activeRun=useRef(run);
  activeRun.current=run;
  latest.current=frame;
  const overlayRef=useRef(overlay);overlayRef.current=overlay;
  useEffect(()=>{
    if(!host.current)return;
    const el=host.current;let disposed=false,animation=0;
    let renderer:THREE.WebGLRenderer;
    try{renderer=new THREE.WebGLRenderer({antialias:true,alpha:true,powerPreference:'high-performance'});}catch{setError('三维渲染不可用，请检查浏览器 WebGL 支持。');setLoading(false);return;}
    renderer.setPixelRatio(Math.min(window.devicePixelRatio,2));renderer.shadowMap.enabled=true;renderer.shadowMap.type=THREE.PCFSoftShadowMap;
    renderer.outputColorSpace=THREE.SRGBColorSpace;renderer.toneMapping=THREE.ACESFilmicToneMapping;renderer.toneMappingExposure=1.25;el.appendChild(renderer.domElement);
    const scene=new THREE.Scene();scene.fog=new THREE.FogExp2(0x171d23,.23);
    const camera=new THREE.PerspectiveCamera(36,1,.005,20);camera.up.set(0,0,1);
    const controls=new OrbitControls(camera,renderer.domElement);controls.enableDamping=true;controls.minDistance=.4;controls.maxDistance=3;
    controls.maxPolarAngle=Math.PI*.89;controls.target.set(0,0,.27);
    const home=()=>{camera.position.set(.9,-1.12,.9);controls.target.set(0,0,.26);controls.update();};home();reset.current=home;
    changeView.current=view=>{
      controls.target.set(0,0,.26);
      if(view==='front')camera.position.set(0,-1.58,.26);
      if(view==='side')camera.position.set(1.58,0,.26);
      if(view==='top')camera.position.set(0,-.001,1.84);
      controls.update();
    };
    scene.add(new THREE.HemisphereLight(0xbfd8eb,0x222b30,3));
    const key=new THREE.DirectionalLight(0xffe6d0,3.5);key.position.set(1,-1,2);key.castShadow=true;
    key.shadow.mapSize.set(2048,2048);Object.assign(key.shadow.camera,{left:-.8,right:.8,top:.8,bottom:-.8,near:.1,far:5});key.shadow.bias=-.0003;scene.add(key);
    const rim=new THREE.DirectionalLight(0x7bc7d7,2);rim.position.set(-1,.5,1);scene.add(rim);
    const floor=new THREE.Mesh(new THREE.PlaneGeometry(200,200),new THREE.MeshStandardMaterial({color:0x131d29,roughness:.95,metalness:.05}));
    floor.position.z=-.002;floor.receiveShadow=true;scene.add(floor);
    const gridHelper=new THREE.GridHelper(4,80,0x617c94,0x30485d);gridHelper.rotation.x=Math.PI/2;gridHelper.position.z=-.001;
    (gridHelper.material as THREE.Material).transparent=true;(gridHelper.material as THREE.Material).opacity=.31;scene.add(gridHelper);gridToggle.current=()=>gridHelper.visible=!gridHelper.visible;
    const meshes:Record<string,THREE.Mesh>={};const loader=new STLLoader();let count=0;
    Object.entries(colors).forEach(([name,color])=>loader.load(`/meshes/${name}.stl`,geometry=>{
      if(disposed){geometry.dispose();return;}
      geometry.computeVertexNormals();const material=new THREE.MeshStandardMaterial({color,roughness:name==='rocket_body'?.4:.48,metalness:name==='rocket_body'?.12:.55});
      const mesh=new THREE.Mesh(geometry,material);mesh.castShadow=true;mesh.receiveShadow=true;mesh.visible=false;meshes[name]=mesh;scene.add(mesh);
      if(++count===5)setLoading(false);
    },undefined,()=>{if(!disposed){setError('模型网格读取失败，请检查本地仿真服务。');setLoading(false);}}));
    wireToggle.current=()=>Object.values(meshes).forEach(m=>{(m.material as THREE.MeshStandardMaterial).wireframe=!(m.material as THREE.MeshStandardMaterial).wireframe;});
    const arrow=new THREE.ArrowHelper(new THREE.Vector3(0,0,1),new THREE.Vector3(0,0,.15),.1,0xe4a26e,.015,.008);scene.add(arrow);arrow.visible=false;
    const center=new THREE.Mesh(new THREE.SphereGeometry(.008,18,12),new THREE.MeshBasicMaterial({color:0xe1ac76,depthTest:false}));center.renderOrder=10;scene.add(center);
    const total=new THREE.Mesh(new THREE.SphereGeometry(.006,16,12),new THREE.MeshBasicMaterial({color:0x79c6c5,depthTest:false}));total.renderOrder=11;scene.add(total);
    const ellipsoid=new THREE.Mesh(new THREE.SphereGeometry(1,24,16),new THREE.MeshBasicMaterial({color:0xe1ac76,transparent:true,opacity:.18,wireframe:true,depthTest:false}));ellipsoid.renderOrder=9;scene.add(ellipsoid);
    const cgAxes=new THREE.AxesHelper(.07);scene.add(cgAxes);
    const resize=new ResizeObserver(()=>{
      const w=el.clientWidth,h=el.clientHeight;
      if(!w||!h)return;
      renderer.setSize(w,h);
      camera.aspect=w/h;
      // 窄窗口按水平视野适配台架，保留用户当前的相机位置。
      const halfAngle=THREE.MathUtils.degToRad(18);
      camera.fov=THREE.MathUtils.radToDeg(2*Math.atan(Math.tan(halfAngle)/Math.min(1,camera.aspect)));
      camera.updateProjectionMatrix();
    });
    resize.observe(el);
    const drag=interactive===undefined?null:modelDrag(renderer.domElement,camera,controls,scene,meshes,()=>activeRun.current,setDragText);
    const draw=()=>{
      if(disposed)return;
      const f=latest.current;
      f?.pose.forEach((p:Pose)=>{const m=meshes[p.name];if(m){m.position.fromArray(p.position);m.quaternion.set(p.quaternion[1],p.quaternion[2],p.quaternion[3],p.quaternion[0]);m.visible=true;}});
      arrow.visible=!!f&&f.thrust>.03;
      if(f?.thrust_origin&&f?.thrust_direction){
        const dir=new THREE.Vector3().fromArray(f.thrust_direction).normalize();
        arrow.position.fromArray(f.thrust_origin);
        arrow.setDirection(dir);arrow.setLength(.035+Math.min(f.thrust/12,.8)*.16,.018,.009);
      }
      const o=overlayRef.current;center.visible=total.visible=cgAxes.visible=!!o;ellipsoid.visible=!!o?.showInertia;
      if(o){
        center.position.fromArray(o.body.com_world);total.position.fromArray(o.totalCom);cgAxes.position.copy(center.position);
        ellipsoid.position.copy(center.position);const q=o.body.inertia_quaternion;ellipsoid.quaternion.set(q[1],q[2],q[3],q[0]);
        const moments=o.body.inertia_kg_m2,scale=moments.map((v,i)=>Math.sqrt(Math.max(1e-8,2.5*(moments[(i+1)%3]+moments[(i+2)%3]-v)/o.body.mass_kg)));
        ellipsoid.scale.fromArray(scale);
      }
      drag?.update();
      if(controls.enabled)controls.update();
      renderer.render(scene,camera);animation=requestAnimationFrame(draw);
    };draw();
    return()=>{disposed=true;cancelAnimationFrame(animation);resize.disconnect();drag?.dispose();controls.dispose();scene.traverse(o=>{if(o instanceof THREE.Mesh){o.geometry.dispose();(Array.isArray(o.material)?o.material:[o.material]).forEach(m=>m.dispose());}});renderer.dispose();renderer.domElement.remove();};
  },[]);
  return <div ref={container} className="scene-wrap"><div className="scene-canvas" aria-label="三维视图，拖动旋转，滚轮缩放" ref={host}/>
    <div className="scene-label"><span className={deviceStatus&&!deviceStatus.live?'offline-dot':'live-dot'}/>{deviceStatus?deviceStatus.text:overlay?'质量分布':run?(dragText||'拖动箭体施力 · 拖动空白旋转'):'双轴台架'}</div>
    <div className="scene-tools">
      <button title="正视图" onClick={()=>changeView.current('front')}>正</button>
      <button title="侧视图" onClick={()=>changeView.current('side')}>侧</button>
      <button title="俯视图" onClick={()=>changeView.current('top')}>俯</button>
      <button title="恢复视角" onClick={()=>reset.current()}><RotateCcw size={16}/></button><button title="网格" aria-pressed={grid} className={grid?'selected':''} onClick={()=>{gridToggle.current();setGrid(!grid);}}><Grid2X2 size={16}/></button><button title="线框" disabled={loading} aria-pressed={wire} className={wire?'selected':''} onClick={()=>{wireToggle.current();setWire(!wire);}}><Box size={16}/></button>
      {document.fullscreenEnabled&&<button title={fullscreen?'退出全屏':'全屏'} onClick={toggleFullscreen}>
        {fullscreen?<Minimize size={16}/>:<Maximize size={16}/>}
      </button>}
    </div>
    {viewError&&<div className="view-error" role="alert">{viewError}</div>}

    {loading&&<div className="scene-loading"><LoaderCircle className="spin" size={25}/><span>正在加载模型</span></div>}
    {error&&<div className="scene-loading error">{error}</div>}
    <div className="axis-key"><b className="axis-x">X</b><b className="axis-y">Y</b><b className="axis-z">Z</b></div>
  </div>;
}
