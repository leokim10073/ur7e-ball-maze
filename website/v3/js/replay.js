/* 3D replay of a real robot run (three.js) */
{
const D=window.MAZE_DATA;
const sim=[
{m:'L1',c:'PID',t:13.74,s:0.14,w:'0.1'},
{m:'L1',c:'LQR',t:8.27,s:0.45,w:'1.1'},
{m:'L1',c:'MPC',t:8.55,s:1.09,w:'4.0'},
{m:'L2',c:'PID',t:18.99,s:0.26,w:'0.3'},
{m:'L2',c:'LQR',t:11.98,s:0.29,w:'1.3'},
{m:'L2',c:'MPC',t:19.88,s:7.62,w:'37.5'}];
const max=Math.max(...sim.map(r=>r.t));
document.getElementById('simtab').innerHTML=sim.map((r,i)=>`<tr class="${r.c==='LQR'?'hi':''} ${i===3?'grp':''}"><td>${i%3===0?r.m:''}</td><td>${r.c}</td><td class="n">${r.t.toFixed(2)} ± ${r.s.toFixed(2)}</td><td class="n">${r.w}</td></tr>`).join('');
document.getElementById('bars').innerHTML=['L1','L2'].map(m=>`<h4>${m}: mean time to goal in MuJoCo</h4>`+sim.filter(r=>r.m===m).map(r=>`<div class="r ${r.c==='LQR'?'lqr':''}"><span>${r.c}</span><div class="t"><i style="width:${(r.t/max*100).toFixed(1)}%"></i></div><span class="n">${r.t.toFixed(1)} s</span></div>`).join('')).join('');

const $=id=>document.getElementById(id);
const reduce=matchMedia('(prefers-reduced-motion: reduce)').matches;
let lv="L1",cn="mpc",ex=3,t0=null,hold=0,raf=0;
const run=()=>D[lv+'_'+cn];

/* ---------- top-view inset (SVG, board frame in mm, y up) ---------- */
const svg=$('svg');
function buildTop(){
  const L=D.levels[lv];
  const walls=L.walls.map(w=>`<rect x="${w[0]}" y="${w[1]}" width="${w[3]-w[0]}" height="${w[4]-w[1]}"/>`).join('');
  const pads=[[-150,150],[92,150],[-150,-208],[92,-208]].map(p=>`<rect x="${p[0]}" y="${p[1]}" width="58" height="58" fill="#E6EBEF"/><rect x="${p[0]+11}" y="${p[1]+11}" width="36" height="36" fill="#000"/>`).join('');
  svg.innerHTML=`<g transform="scale(1,-1)">${pads}<rect x="-200" y="-30" width="50" height="60" fill="#C9D2DA"/><rect x="-150" y="-150" width="300" height="300" fill="#E9B93A"/>
  ${cn==='mpc'?L.corr.map(c=>`<rect x="${c[0]}" y="${c[2]}" width="${c[1]-c[0]}" height="${c[3]-c[2]}" fill="#2FC9D6" fill-opacity=".12" stroke="#2FC9D6" stroke-opacity=".6" stroke-width="1"/>`).join(''):''}<polyline points="${L.route.map(p=>p.join(',')).join(' ')}" fill="none" stroke="#2FC9D6" stroke-width="3"/>
  <circle cx="${L.goal[0]}" cy="${L.goal[1]}" r="17" fill="#000"/>
  <g fill="#1E1E1C">${walls}</g>
  <polyline id="trail2" fill="none" stroke="#F2D22E" stroke-width="4" stroke-linejoin="round"/>
  <circle id="ball2" r="12.5" fill="#000" stroke="#fff" stroke-width="3"/></g>`;
}

/* ---------- 3D scene (ROS frame, z up, metres) ---------- */
const has3d=!!window.THREE;
let R3=null;
if(has3d){
  const T=THREE,cv=$('c3d'),box=$('view3d');
  const renderer=new T.WebGLRenderer({canvas:cv,antialias:true,alpha:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,2));
  renderer.shadowMap.enabled=true;renderer.shadowMap.type=T.PCFSoftShadowMap;
  renderer.outputEncoding=T.sRGBEncoding;
  const scene=new T.Scene();
  const cam=new T.PerspectiveCamera(32,1,0.05,20);
  const world=new T.Group();world.rotation.x=-Math.PI/2;scene.add(world);
  const P=(x,y,z)=>new T.Vector3(x,z,-y);            // ROS point -> three
  cam.position.copy(P(1.42,-0.98,0.92));
  const ctl=new T.OrbitControls(cam,cv);
  ctl.target.copy(P(0.56,0.0,0.33));ctl.enablePan=false;ctl.enableDamping=true;
  ctl.minDistance=0.7;ctl.maxDistance=4.2;ctl.maxPolarAngle=Math.PI*0.49;
  ctl.autoRotate=!reduce;ctl.autoRotateSpeed=0.35;
  ctl.addEventListener('start',()=>{ctl.autoRotate=false;$('hint').style.opacity=0;});
  scene.add(new T.HemisphereLight(0xdfe9f3,0x1a2633,0.75));
  const sun=new T.DirectionalLight(0xffffff,0.95);sun.position.copy(P(1.6,-1.8,2.6));sun.castShadow=true;
  sun.shadow.mapSize.set(2048,2048);Object.assign(sun.shadow.camera,{left:-1.2,right:1.2,top:1.2,bottom:-1.2,near:0.5,far:6});
  scene.add(sun);sun.target.position.copy(P(0.4,0,0));scene.add(sun.target);
  const M=(c,r=0.55,m=0.1)=>new T.MeshStandardMaterial({color:c,roughness:r,metalness:m});
  const mArm=M(0xD9DEE3,0.45,0.15),mCap=M(0x2B3642,0.5,0.2),mRing=M(0x2FC9D6,0.4,0.1),mGrip=M(0x1E252D,0.6,0.2),mFing=M(0x8A949E,0.4,0.4);
  const mPlate=M(0xE9B93A,0.8,0),mWall=M(0x1E1E1C,0.7,0),mTab=M(0xC9D2DA,0.8,0),mBlack=M(0x0C1822,0.9,0),mBall=M(0x111111,0.2,0.3);
  // table
  const table=new T.Mesh(new T.PlaneGeometry(4,4),new T.ShadowMaterial({opacity:0.32}));
  table.receiveShadow=true;world.add(table);
  const grid=new T.GridHelper(3,30,0x35506a,0x223444);grid.rotation.x=Math.PI/2;grid.position.z=0.0005;grid.material.transparent=true;grid.material.opacity=0.45;world.add(grid);
  const cyl=(r,mat)=>{const m=new T.Mesh(new T.CylinderGeometry(r,r,1,40),mat);m.castShadow=true;world.add(m);return m;};
  const Y=new T.Vector3(0,1,0);
  function seg(mesh,a,b){ // a,b ROS Vector3 (world group coords)
    const d=b.clone().sub(a),L=d.length();mesh.position.copy(a).add(b).multiplyScalar(0.5);
    mesh.quaternion.setFromUnitVectors(Y,d.normalize());mesh.scale.set(1,Math.max(L,1e-4),1);
  }
  // robot parts
  const base=cyl(0.075,mCap),baseTop=cyl(0.064,mArm);
  const hous=[0.062,0.062,0.052,0.046,0.046,0.046].map((r,i)=>cyl(r,i<1?mArm:mArm));
  const caps=[0,1,2,3,4,5].map(i=>cyl([0.063,0.063,0.053,0.047,0.047,0.047][i],mCap));
  const rings=[1,2,3,4,5].map(i=>cyl([0.0635,0.0535,0.0475,0.0475,0.0475][i-1],mRing));
  const upper=cyl(0.046,mArm),fore=cyl(0.038,mArm),w1=cyl(0.04,mArm),w2=cyl(0.04,mArm);
  const flange=cyl(0.032,mCap);
  // gripper (tool0 frame) and board (board frame) as groups positioned by matrix
  const tool=new T.Group();tool.matrixAutoUpdate=false;world.add(tool);
  const bx=(sx,sy,sz,mat,x,y,z,parent)=>{const m=new T.Mesh(new T.BoxGeometry(sx,sy,sz),mat);m.position.set(x,y,z);m.castShadow=true;m.receiveShadow=true;parent.add(m);return m;};
  bx(0.075,0.09,0.1,mGrip,0,0,0.06,tool);
  bx(0.008,0.021,0.042,mFing,0.0105,0,0.131,tool);bx(0.008,0.021,0.042,mFing,-0.0105,0,0.131,tool);
  const board=new T.Group();board.matrixAutoUpdate=false;world.add(board);
  const boardParts=new T.Group();board.add(boardParts);
  const mm=v=>v/1000;
  const ballM=new T.Mesh(new T.SphereGeometry(0.0125,32,24),mBall);ballM.castShadow=true;board.add(ballM);
  const trailGeo=new T.BufferGeometry();const trailPos=new Float32Array(3*1200);trailGeo.setAttribute('position',new T.BufferAttribute(trailPos,3));
  const trail=new T.Line(trailGeo,new T.LineBasicMaterial({color:0xF2D22E}));board.add(trail);
  // overhead camera (sim.yaml: position 0.87,0,1.40, looking down)
  const camBox=new T.Mesh(new T.BoxGeometry(0.03,0.095,0.03),mGrip);camBox.position.set(0.87,0,1.40);world.add(camBox);
  const fr=new T.LineSegments(new T.BufferGeometry(),new T.LineDashedMaterial({color:0x2FC9D6,dashSize:0.02,gapSize:0.02,transparent:true,opacity:0.35}));world.add(fr);
  function buildBoard(){
    boardParts.clear();const L=D.levels[lv];
    bx(0.3,0.3,0.006,mPlate,0,0,-0.003,boardParts);
    [[-150,150],[92,150],[-150,-208],[92,-208]].forEach(p=>{bx(0.058,0.058,0.006,mPlate,mm(p[0]+29),mm(p[1]+29),-0.003,boardParts);bx(0.036,0.036,0.0008,mBlack,mm(p[0]+29),mm(p[1]+29),0.0004,boardParts);});
    bx(0.05,0.06,0.012,mTab,-0.175,0,0,boardParts);
    L.walls.forEach(w=>bx(mm(w[3]-w[0]),mm(w[4]-w[1]),mm(w[5]-w[2]),mWall,mm((w[0]+w[3])/2),mm((w[1]+w[4])/2),mm((w[2]+w[5])/2),boardParts));
    const g=new T.Mesh(new T.CircleGeometry(0.017,40),mBlack);g.position.set(mm(L.goal[0]),mm(L.goal[1]),0.0004);boardParts.add(g);
  }
  // kinematics
  const K=D.arm,base0=new T.Matrix4().makeScale(-1,-1,1);
  const Tm=new T.Matrix4().set(...K.Tmount.flat());
  function dh(q,i){const ct=Math.cos(q),st=Math.sin(q),ca=Math.cos(K.alpha[i]),sa=Math.sin(K.alpha[i]);
    return new T.Matrix4().set(ct,-st*ca,st*sa,K.a[i]*ct, st,ct*ca,-ct*sa,K.a[i]*st, 0,sa,ca,K.d[i], 0,0,0,1);}
  const o=m=>new T.Vector3().setFromMatrixPosition(m), z=m=>new T.Vector3().setFromMatrixColumn(m,2).normalize();
  function pose(q){
    const F=[base0.clone()];for(let i=0;i<6;i++)F.push(F[i].clone().multiply(dh(q[i],i)));
    const O=F.map(o),Z=F.map(z);
    const at=(i,off)=>O[i].clone().addScaledVector(Z[i],off);
    seg(base,new T.Vector3(0,0,0),new T.Vector3(0,0,0.03));seg(baseTop,new T.Vector3(0,0,0.03),new T.Vector3(0,0,0.11));
    // joint housings: joint i+1 turns about z of frame i
    const hc=[[0,0.11,0.21],[1,0.07,0.21],[2,0.0,0.17],[3,0.02,0.15],[4,-0.05,0.05],[5,-0.045,0.045]];
    hc.forEach(([i,a0,a1],k)=>{
      const lo=at(i,a0),hi=at(i,a1);
      seg(hous[k],lo,hi);
      seg(caps[k],hi.clone().addScaledVector(Z[i],-0.006),hi.clone().addScaledVector(Z[i],0.003));
      if(k>0)seg(rings[k-1],lo.clone().addScaledVector(Z[i],0.004),lo.clone().addScaledVector(Z[i],0.011));
    });
    seg(upper,at(1,0.138),at(2,0.138));
    seg(fore,at(2,0.03),at(3,0.03));
    seg(w1,O[3].clone().addScaledVector(Z[3],0.075),O[4]);
    seg(w2,O[4],O[5]);
    seg(flange,O[6].clone().addScaledVector(Z[6],-0.012),O[6]);
    tool.matrix.copy(F[6]);
    const B=F[6].clone().multiply(Tm);board.matrix.copy(B);
    // camera frustum to the plate corners
    const pts=[];[[-0.15,-0.15],[0.15,-0.15],[0.15,0.15],[-0.15,0.15]].forEach(c=>{pts.push(0.87,0,1.385);const v=new T.Vector3(c[0],c[1],0).applyMatrix4(B);pts.push(v.x,v.y,v.z);});
    fr.geometry.setAttribute('position',new T.Float32BufferAttribute(pts,3));fr.computeLineDistances();
  }
  function resize(){const w=box.clientWidth,h=box.clientHeight;renderer.setSize(w,h,false);cam.aspect=w/h;cam.updateProjectionMatrix();}
  const ro=new ResizeObserver(resize);ro.observe(box);resize();
  R3={buildBoard,pose,render:()=>{ctl.update();renderer.render(scene,cam);},ball:ballM,trail,trailGeo,trailPos};
}else{ $('view3d').classList.add('no3d'); }

function frame(i){
  const d=run(),n=d.pos.length;i=Math.max(0,Math.min(i,n-1));
  const p=d.pos[i],tl=d.tilt[i];
  $('ball2').setAttribute('cx',p[0]);$('ball2').setAttribute('cy',p[1]);
  $('trail2').setAttribute('points',d.pos.slice(0,i+1).map(q=>q[0]+','+q[1]).join(' '));
  if(R3){
    R3.pose(D.q[lv+'_'+cn+'_'+ex][i]);
    R3.ball.position.set(p[0]/1000,p[1]/1000,0.0125);
    const m=Math.min(i+1,400),s=Math.max(0,i+1-m);
    for(let k=0;k<m;k++){const q=d.pos[s+k];R3.trailPos[3*k]=q[0]/1000;R3.trailPos[3*k+1]=q[1]/1000;R3.trailPos[3*k+2]=0.0015;}
    R3.trailGeo.attributes.position.needsUpdate=true;R3.trailGeo.setDrawRange(0,m);
  }
  const t=i/d.rate;
  $('r-t').textContent=t.toFixed(2)+' s';
  $('r-tx').textContent=(tl[0]>=0?'+':'−')+Math.abs(tl[0]).toFixed(2)+'°';
  $('r-ty').textContent=(tl[1]>=0?'+':'−')+Math.abs(tl[1]).toFixed(2)+'°';
}
let cur=0;
function loop(ts){
  const d=run();
  if(!reduce){
    if(t0===null)t0=ts;
    cur=Math.floor((ts-t0)/1000*d.rate);
    if(cur>=d.pos.length-1){cur=d.pos.length-1;if(!hold)hold=ts;if(ts-hold>2000){t0=null;hold=0;}}
  }
  frame(cur);if(R3)R3.render();
  raf=requestAnimationFrame(loop);
}
function build(){buildTop();if(R3)R3.buildBoard();{const M={L1_pid:'9.6',L1_lqr:'≈10.0',L1_mpc:'7.4',L2_pid:'≈14.7',L2_lqr:'18.5',L2_mpc:'≈20.7'}[lv+'_'+cn];$('r-g').textContent=run().t_goal.toFixed(2)+' s';$('r-w').textContent=M+' s';}t0=null;hold=0;cur=reduce?run().pos.length-1:0;}
function setPressed(ids,on){ids.forEach(x=>$(x).setAttribute('aria-pressed',x===on));}
$('m-L1').onclick=()=>{lv='L1';setPressed(['m-L1','m-L2'],'m-L1');build();};
$('m-L2').onclick=()=>{lv='L2';setPressed(['m-L1','m-L2'],'m-L2');build();};
['lqr','pid','mpc'].forEach(c=>$('c-'+c).onclick=()=>{cn=c;setPressed(['c-lqr','c-pid','c-mpc'],'c-'+c);build();});
$('x-1').onclick=()=>{ex=1;setPressed(['x-1','x-3'],'x-1');};
$('x-3').onclick=()=>{ex=3;setPressed(['x-1','x-3'],'x-3');};
$('replay').onclick=()=>{t0=null;hold=0;cur=0;};
build();raf=requestAnimationFrame(loop);
}
