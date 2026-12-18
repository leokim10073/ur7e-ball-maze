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
if(document.getElementById('simtab'))document.getElementById('simtab').innerHTML=sim.map((r,i)=>`<tr class="${r.c==='LQR'?'hi':''} ${i===3?'grp':''}"><td>${i%3===0?r.m:''}</td><td>${r.c}</td><td class="n">${r.t.toFixed(2)} ± ${r.s.toFixed(2)}</td><td class="n">${r.w}</td></tr>`).join('');
if(document.getElementById('bars'))document.getElementById('bars').innerHTML=['L1','L2'].map(m=>`<h4>${m}: mean time to goal in MuJoCo</h4>`+sim.filter(r=>r.m===m).map(r=>`<div class="r ${r.c==='LQR'?'lqr':''}"><span>${r.c}</span><div class="t"><i style="width:${(r.t/max*100).toFixed(1)}%"></i></div><span class="n">${r.t.toFixed(1)} s</span></div>`).join('')).join('');

const $=id=>document.getElementById(id);
const reduce=matchMedia('(prefers-reduced-motion: reduce)').matches;
let lv="L1",cn="mpc",t0=null,hold=0,raf=0;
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
  const homePos=P(0.58,1.94,1.39),homeTgt=P(0.31,0.0,0.48);   // from the board side, as in the lab photo, with the webcam in frame
  cam.position.copy(homePos);
  const ctl=new T.OrbitControls(cam,cv);
  ctl.target.copy(homeTgt);ctl.enablePan=false;ctl.enableDamping=true;
  ctl.minDistance=0.7;ctl.maxDistance=4.2;ctl.maxPolarAngle=Math.PI*0.49;
  ctl.autoRotate=!reduce;ctl.autoRotateSpeed=0.35;
  ctl.addEventListener('start',()=>{ctl.autoRotate=false;$('hint').style.opacity=0;if(top&&!fly)setTop(false);});
  /* top-view button: fly the camera to straight above the board and back */
  const topBtn=$('topview'),topLbl=$('topview-l');
  let top=false,fly=null;
  function setTop(on){top=on;topLbl.textContent=on?'Back to 3D view':'Top view';topBtn.classList.toggle('on',on);fr.visible=camRig.visible=!on;}
  function flyTo(pos,tgt){
    const s0=new T.Spherical().setFromVector3(cam.position.clone().sub(ctl.target)),s1=new T.Spherical().setFromVector3(pos.clone().sub(tgt));
    let dth=s1.theta-s0.theta;dth-=2*Math.PI*Math.round(dth/(2*Math.PI));   // turn the short way round
    fly={s0,s1,dth,t0:ctl.target.clone(),t1:tgt.clone(),start:performance.now(),ms:reduce?0:700};
    ctl.enabled=false;ctl.autoRotate=false;$('hint').style.opacity=0;
  }
  function flyStep(){
    const f=fly,u=f.ms?Math.min(1,(performance.now()-f.start)/f.ms):1,e=u*u*(3-2*u);
    const tg=f.t0.clone().lerp(f.t1,e);
    cam.position.setFromSpherical(new T.Spherical(f.s0.radius+(f.s1.radius-f.s0.radius)*e,f.s0.phi+(f.s1.phi-f.s0.phi)*e,f.s0.theta+f.dth*e)).add(tg);
    cam.lookAt(tg);
    if(u>=1){ctl.target.copy(f.t1);ctl.enabled=true;fly=null;ctl.update();}
  }
  topBtn.onclick=()=>{
    if(top){setTop(false);flyTo(homePos,homeTgt);return;}
    // straight above the board centre, board +y up on the screen, the same way round as the small drawing
    const B=new T.Matrix4().multiplyMatrices(world.matrixWorld,board.matrix);
    const c=new T.Vector3().setFromMatrixPosition(B),y=new T.Vector3().setFromMatrixColumn(B,1);y.y=0;y.normalize();
    setTop(true);flyTo(c.clone().add(new T.Vector3(0,1.05,0)).addScaledVector(y,-0.012),c);
  };
  scene.add(new T.HemisphereLight(0xdfe9f3,0x1a2633,0.75));
  const sun=new T.DirectionalLight(0xffffff,0.95);sun.position.copy(P(1.6,-1.8,2.6));sun.castShadow=true;
  sun.shadow.mapSize.set(2048,2048);Object.assign(sun.shadow.camera,{left:-1.2,right:1.2,top:1.2,bottom:-1.2,near:0.5,far:6});
  scene.add(sun);sun.target.position.copy(P(0.4,0,0));scene.add(sun.target);
  const M=(c,r=0.55,m=0.1)=>new T.MeshStandardMaterial({color:c,roughness:r,metalness:m});
  // UR e-Series colours: grey cast housings, light-blue lids, bright aluminium tubes, black seams
  const mHouse=M(0x626970,0.55,0.2),mTube=M(0xB4BAC0,0.25,0.4),mLid=M(0x6FA9D6,0.5,0.05),mSeam=M(0x14181C,0.6,0.1),mGrip=M(0x1B1F24,0.5,0.2),mFing=M(0xB4B8BC,0.35,0.45),mRoute=M(0x2FC9D6,0.4,0.1);
  const mPlate=M(0xE9B93A,0.8,0),mWall=M(0x1E1E1C,0.7,0),mTab=M(0xC9D2DA,0.8,0),mBlack=M(0x0C1822,0.9,0),mBall=M(0x111111,0.2,0.3);
  // table
  const table=new T.Mesh(new T.PlaneGeometry(4,4),new T.ShadowMaterial({opacity:0.32}));
  table.receiveShadow=true;world.add(table);
  const grid=new T.GridHelper(3,30,0x35506a,0x223444);grid.rotation.x=Math.PI/2;grid.position.z=0.0005;grid.material.transparent=true;grid.material.opacity=0.45;world.add(grid);
  const add=(geo,mat)=>{const m=new T.Mesh(geo,mat);m.castShadow=true;m.receiveShadow=true;world.add(m);return m;};
  const cyl=(r,mat)=>add(new T.CylinderGeometry(r,r,1,48),mat);
  const Y=new T.Vector3(0,1,0);
  function seg(mesh,a,b){ // unit cylinder stretched from a to b (ROS points in the world group)
    const d=b.clone().sub(a),L=d.length();mesh.position.copy(a).add(b).multiplyScalar(0.5);
    mesh.quaternion.setFromUnitVectors(Y,d.normalize());mesh.scale.set(1,Math.max(L,1e-4),1);
  }
  function put(mesh,a,dir){mesh.position.copy(a);mesh.quaternion.setFromUnitVectors(Y,dir.clone().normalize());} // fixed-size part at a, its axis along dir
  // UR7e shapes. Sizes follow the UR5e/UR7e drawing: 150 mm base flange, about 120 mm shoulder and
  // elbow joints, 75 mm wrist joints, tubes for the upper arm and forearm. Every part is placed from
  // the DH frames in pose(), so the joint axes and link lengths are the real ones.
  const RJ=0.060,RE=0.055,RW=0.0375,RU=0.043,RF=0.035;   // shoulder, elbow, wrist joint radius; upper-arm, forearm tube radius
  const lidGeo=r=>new T.LatheGeometry([[r,0],[r,0.005],[r-0.002,0.009],[r-0.006,0.012],[r-0.014,0.0135],[0,0.0135]].map(p=>new T.Vector2(p[0],p[1])),48);
  const lid=(r,mat)=>add(lidGeo(r),mat);                 // rounded end of a joint housing; light blue where the UR has its lid
  const neck=(r0,r1,len)=>{const pts=[];for(let k=0;k<=10;k++){const u=k/10,e=u*u*(3-2*u);pts.push(new T.Vector2(r0+(r1-r0)*e,0.02+(len-0.02)*u));}return add(new T.LatheGeometry(pts,48),mTube);}; // flare where a tube meets its joint
  const A={
    foot:cyl(0.075,mSeam),base:cyl(RJ+0.002,mHouse),
    sh1:cyl(RJ,mHouse),shLid:lid(RJ,mLid),sh2:cyl(RJ,mHouse),shEnd:lid(RJ,mHouse),
    ua1:cyl(RJ,mHouse),ua1Lid:lid(RJ,mLid),upper:cyl(RU,mTube),uaN1:neck(RJ*0.93,RU,0.115),uaN2:neck(RE*0.93,RU,0.105),ua2:cyl(RE,mHouse),ua2Lid:lid(RE,mLid),
    fa1:cyl(RE,mHouse),fa1End:lid(RE,mHouse),fore:cyl(RF,mTube),faN1:neck(RE*0.9,RF,0.105),faN2:neck(RW*0.98,RF,0.07),fa2:cyl(RW,mHouse),fa2Lid:lid(RW,mLid),
    w1a:cyl(RW,mHouse),w1End:lid(RW,mHouse),w1b:cyl(RW,mHouse),w1Lid:lid(RW,mLid),
    w2a:cyl(RW,mHouse),w2End:lid(RW,mHouse),w2b:cyl(RW,mHouse),w2Lid:lid(RW,mLid),
    w3:cyl(RW,mHouse),flange:cyl(0.0315,mSeam),
    seam:[RJ,RJ,RE,RW,RW,RW].map(r=>cyl(r+0.0006,mSeam))
  };
  // gripper (tool0 frame) and board (board frame) as groups positioned by matrix
  const tool=new T.Group();tool.matrixAutoUpdate=false;world.add(tool);
  const bx=(sx,sy,sz,mat,x,y,z,parent)=>{const m=new T.Mesh(new T.BoxGeometry(sx,sy,sz),mat);m.position.set(x,y,z);m.castShadow=true;m.receiveShadow=true;parent.add(m);return m;};
  // Robotiq Hand-E (sizes from scene_builder.py): 11 mm coupling, 75 mm housing, finger mounting face at
  // z = 110 mm, two 21 x 40 mm fingers closed on the 12 mm grip tab. Tool frame: z approach, x closing axis.
  const tc=(r,z0,z1,mat)=>{const m=new T.Mesh(new T.CylinderGeometry(r,r,z1-z0,40),mat);m.rotation.x=Math.PI/2;m.position.z=(z0+z1)/2;m.castShadow=true;tool.add(m);return m;};
  tc(0.0375,0,0.011,mSeam);tc(0.0375,0.012,0.05,mGrip);
  bx(0.075,0.075,0.05,mGrip,0,0,0.071,tool);bx(0.075,0.026,0.009,mSeam,0,0,0.1,tool);
  [1,-1].forEach(s=>{bx(0.014,0.024,0.012,mGrip,s*0.015,0,0.108,tool);bx(0.006,0.021,0.04,mFing,s*0.009,0,0.13,tool);});
  const board=new T.Group();board.matrixAutoUpdate=false;world.add(board);
  const boardParts=new T.Group();board.add(boardParts);
  const mm=v=>v/1000;
  const ballM=new T.Mesh(new T.SphereGeometry(0.0125,32,24),mBall);ballM.castShadow=true;board.add(ballM);
  const trailGeo=new T.BufferGeometry();const trailPos=new Float32Array(3*1200);trailGeo.setAttribute('position',new T.BufferAttribute(trailPos,3));
  const trail=new T.Line(trailGeo,new T.LineBasicMaterial({color:0xF2D22E}));board.add(trail);
  // overhead webcam. Drawn 0.62 m above the board so it fits in the picture; sim.yaml has it at z = 1.40 m
  const CAMZ=0.95,camRig=new T.Group();world.add(camRig);
  const camBox=new T.Mesh(new T.BoxGeometry(0.03,0.095,0.03),mGrip);camBox.position.set(0.87,0,CAMZ);camRig.add(camBox);
  const lens=new T.Mesh(new T.CylinderGeometry(0.013,0.013,0.012,24),mRoute);lens.rotation.x=Math.PI/2;lens.position.set(0.87,0,CAMZ-0.019);camRig.add(lens);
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
    const neg=v=>v.clone().negate();
    // base (fixed) and shoulder: joint 1 turns about Z0, its lid on top
    seg(A.foot,at(0,0),at(0,0.012));seg(A.base,at(0,0.012),at(0,0.088));seg(A.seam[0],at(0,0.088),at(0,0.094));
    seg(A.sh1,at(0,0.094),at(0,0.2225));put(A.shLid,at(0,0.2225),Z[0]);
    seg(A.sh2,at(1,-0.058),at(1,0.066));put(A.shEnd,at(1,-0.058),neg(Z[1]));seg(A.seam[1],at(1,0.066),at(1,0.072));
    // upper arm: 138 mm out along the shoulder axis, a lidded joint housing at each end
    const u0=at(1,0.138),u1=at(2,0.138),ud=u1.clone().sub(u0);
    seg(A.ua1,at(1,0.072),at(1,0.196));put(A.ua1Lid,at(1,0.196),Z[1]);
    seg(A.upper,u0,u1);put(A.uaN1,u0,ud);put(A.uaN2,u1,neg(ud));
    seg(A.ua2,at(2,0.072),at(2,0.196));put(A.ua2Lid,at(2,0.196),Z[2]);seg(A.seam[2],at(2,0.066),at(2,0.072));
    // forearm: back in by 131 mm, so 7 mm off the base axis
    const f0=at(2,0.007),f1=at(3,0.007),fd=f1.clone().sub(f0);
    seg(A.fa1,at(2,-0.05),at(2,0.066));put(A.fa1End,at(2,-0.05),neg(Z[2]));
    seg(A.fore,f0,f1);put(A.faN1,f0,fd);put(A.faN2,f1,neg(fd));
    seg(A.fa2,at(3,-0.034),at(3,0.05));put(A.fa2Lid,at(3,-0.034),neg(Z[3]));seg(A.seam[3],at(3,0.05),at(3,0.054));
    // wrist 1, 2, 3: three 75 mm joints, each with its lid opposite the output side
    seg(A.w1a,at(3,0.054),at(3,K.d[3]+RW));put(A.w1End,at(3,K.d[3]+RW),Z[3]);
    seg(A.w1b,at(4,-0.04),at(4,0.046));put(A.w1Lid,at(4,-0.04),neg(Z[4]));seg(A.seam[4],at(4,0.046),at(4,0.05));
    seg(A.w2a,at(4,0.05),at(4,K.d[4]+RW));put(A.w2End,at(4,K.d[4]+RW),Z[4]);
    seg(A.w2b,at(5,-0.04),at(5,0.064));put(A.w2Lid,at(5,-0.04),neg(Z[5]));seg(A.seam[5],at(5,0.064),at(5,0.068));
    seg(A.w3,at(5,0.068),at(5,K.d[5]-0.007));seg(A.flange,at(5,K.d[5]-0.007),O[6]);
    tool.matrix.copy(F[6]);
    const B=F[6].clone().multiply(Tm);board.matrix.copy(B);
    // camera frustum to the plate corners
    const pts=[];[[-0.15,-0.15],[0.15,-0.15],[0.15,0.15],[-0.15,0.15]].forEach(c=>{pts.push(0.87,0,CAMZ-0.015);const v=new T.Vector3(c[0],c[1],0).applyMatrix4(B);pts.push(v.x,v.y,v.z);});
    fr.geometry.setAttribute('position',new T.Float32BufferAttribute(pts,3));fr.computeLineDistances();
  }
  function resize(){const w=box.clientWidth,h=box.clientHeight;renderer.setSize(w,h,false);cam.aspect=w/h;cam.updateProjectionMatrix();}
  const ro=new ResizeObserver(resize);ro.observe(box);resize();
  R3={buildBoard,pose,render:()=>{if(fly)flyStep();else ctl.update();renderer.render(scene,cam);},ball:ballM,trail,trailGeo,trailPos};
}else{ $('view3d').classList.add('no3d');$('topview').disabled=true; }

function frame(i){
  const d=run(),n=d.pos.length;i=Math.max(0,Math.min(i,n-1));
  const p=d.pos[i],tl=d.tilt[i];
  $('ball2').setAttribute('cx',p[0]);$('ball2').setAttribute('cy',p[1]);
  $('trail2').setAttribute('points',d.pos.slice(0,i+1).map(q=>q[0]+','+q[1]).join(' '));
  if(R3){
    R3.pose(D.q[lv+'_'+cn+'_1'][i]);   // joint angles for the recorded tilt, not exaggerated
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
function build(){buildTop();if(R3)R3.buildBoard();{/* mean time to goal of the 3 runs in the session the replayed run comes from (2026-12-09: pid_pr101 L1, pid_pr101_fix2 L2, lqr_stall2, mpc_rho1e3) */const M={L1_pid:'9.6',L1_lqr:'8.5',L1_mpc:'7.4',L2_pid:'14.5',L2_lqr:'18.5',L2_mpc:'20.5'}[lv+'_'+cn];$('r-g').textContent=run().t_goal.toFixed(2)+' s';$('r-w').textContent=M+' s';const N={L1_pid:[3,3,5,5],L1_lqr:[4,4,5,5],L1_mpc:[3,3,5,5],L2_pid:[3,3,4,5],L2_lqr:[3,3,5,5],L2_mpc:[4,4,5,5]}[lv+'_'+cn];$('r-robot').textContent=N[0]+' / '+N[1];$('r-sim').textContent=N[2]+' / '+N[3];}t0=null;hold=0;cur=reduce?run().pos.length-1:0;}
function setPressed(ids,on){ids.forEach(x=>$(x).setAttribute('aria-pressed',x===on));}
$('m-L1').onclick=()=>{lv='L1';setPressed(['m-L1','m-L2'],'m-L1');build();};
$('m-L2').onclick=()=>{lv='L2';setPressed(['m-L1','m-L2'],'m-L2');build();};
['lqr','pid','mpc'].forEach(c=>$('c-'+c).onclick=()=>{cn=c;setPressed(['c-lqr','c-pid','c-mpc'],'c-'+c);build();});
$('replay').onclick=()=>{t0=null;hold=0;cur=0;};
build();raf=requestAnimationFrame(loop);
}
