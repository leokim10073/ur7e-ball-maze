/* Home page, "What each part of the system does": one recorded camera frame with a numbered note per stage.
   Drawn from assets/frame/frame.json (website/tools/build_frame.py) and assets/frame/perception.json, rect.jpg,
   notfloor.png (the repo's perception code run offline on that frame, website/v3/demo/build_perception.py).
   The three controller arrows are a sketch along the route, not recorded commands. */
(function(){
var LOOP=(function(){
var NS="http://www.w3.org/2000/svg";
var COL={pid:"#2A7AD5",lqr:"#EE6F2D",mpc:"#0FA985",route:"#2FC9D6",maze:"#E9B93A",see:"#FF3D9A",ink:"#10233F",mute:"#506079",rule:"#C3CEDB"};
var RAW="assets/frame/raw.jpg";
var MARKERS_MM=[[-121,179],[121,179],[121,-179],[-121,-179]]; // ids 0..3, board frame (perception.yaml)
var FONT="Archivo,Arial,sans-serif";
var NUM=["None","One","Two","Three","Four"];

function el(n,a,p){var e=document.createElementNS(NS,n);for(var k in a)e.setAttribute(k,a[k]);if(p)p.appendChild(e);return e;}
function h(tag,cls,p,text){var e=document.createElement(tag);if(cls)e.className=cls;if(text!=null)e.textContent=text;if(p)p.appendChild(e);return e;}
function fmt(v,d){var s=Math.abs(v).toFixed(d||0);return (v<0&&+s!==0?"−":"")+s;}
function mag(v){return Math.hypot(v[0],v[1]);}
function pts(a){return a.map(function(p){return p[0].toFixed(1)+","+p[1].toFixed(1);}).join(" ");}

function load(extra){
  var urls=["assets/frame/frame.json","assets/frame/perception.json"].concat(extra||[]);
  return Promise.all(urls.map(function(u){return fetch(u).then(function(r){if(!r.ok)throw new Error(u+" "+r.status);return r.json();});}));
}

/* board (mm) -> image pixel, as a plane homography through the four marker centres of this frame */
function homography(src,dst){
  var A=[],i,j,k;
  for(i=0;i<4;i++){var x=src[i][0],y=src[i][1],u=dst[i][0],v=dst[i][1];
    A.push([x,y,1,0,0,0,-u*x,-u*y,u]);A.push([0,0,0,x,y,1,-v*x,-v*y,v]);}
  for(i=0;i<8;i++){var m=i;for(j=i+1;j<8;j++)if(Math.abs(A[j][i])>Math.abs(A[m][i]))m=j;
    var t=A[i];A[i]=A[m];A[m]=t;
    for(j=0;j<8;j++)if(j!==i){var f=A[j][i]/A[i][i];for(k=i;k<9;k++)A[j][k]-=f*A[i][k];}}
  var H=A.map(function(r,i){return r[8]/r[i];});
  return function(x,y){var w=H[6]*x+H[7]*y+1;return [(H[0]*x+H[1]*y+H[2])/w,(H[3]*x+H[4]*y+H[5])/w];};
}
function boardToPx(f){return homography(MARKERS_MM,f.markers_px);}

/* degrees of tilt -> pixel offset from the ball, fitted to the three arrows already in frame.json, so a new
   arrow (the measured tilt) is drawn exactly like the recorded ones (1 degree = 15 mm on the board) */
function tiltToPx(f){
  var D=[f.cmd_deg,f.others.lqr.cmd_deg,f.others.mpc.cmd_deg],P=["pid","lqr","mpc"].map(function(c){var a=f.arrows_px[c];return [a[1][0]-a[0][0],a[1][1]-a[0][1]];});
  var a=0,b=0,d=0,px=[0,0],py=[0,0];
  D.forEach(function(v,i){a+=v[0]*v[0];b+=v[0]*v[1];d+=v[1]*v[1];px[0]+=P[i][0]*v[0];px[1]+=P[i][0]*v[1];py[0]+=P[i][1]*v[0];py[1]+=P[i][1]*v[1];});
  var det=a*d-b*b,J=[[(px[0]*d-px[1]*b)/det,(px[1]*a-px[0]*b)/det],[(py[0]*d-py[1]*b)/det,(py[1]*a-py[0]*b)/det]];
  return function(deg){return [f.ball_px[0]+J[0][0]*deg[0]+J[0][1]*deg[1],f.ball_px[1]+J[1][0]*deg[0]+J[1][1]*deg[1]];};
}

var uid=0;
function arrow(g,defs,a,b,color,opt){
  opt=opt||{};var id="lp-ah-"+(uid++),w=opt.width||6;
  var m=el("marker",{id:id,viewBox:"0 0 10 10",refX:8,refY:5,markerWidth:4,markerHeight:4,orient:"auto"},defs);
  el("path",{d:"M0,0L10,5L0,10z",fill:color},m);
  if(!opt.flat)el("line",{x1:a[0],y1:a[1],x2:b[0],y2:b[1],stroke:"#000","stroke-width":w+3,"stroke-linecap":"round",opacity:.35},g);
  var l=el("line",{x1:a[0],y1:a[1],x2:b[0],y2:b[1],stroke:color,"stroke-width":w,"stroke-linecap":"round","marker-end":"url(#"+id+")"},g);
  if(opt.dash)l.setAttribute("stroke-dasharray",opt.dash);
  return l;
}

/* The camera frame with one <g class="lp-lyr" data-k="..."> per thing drawn on it. */
function frame(svg,f,p,viewBox,opt){
  opt=opt||{};var k=opt.arrowScale||1,aw=opt.thin?{width:4.5}:{};
  function far(a){return [a[0][0]+(a[1][0]-a[0][0])*k,a[0][1]+(a[1][1]-a[0][1])*k];}
  svg.setAttribute("viewBox",viewBox);
  el("image",{href:opt.img||RAW,x:0,y:0,width:f.size[0],height:f.size[1]},svg);
  var defs=el("defs",{},svg),L={};
  ["outline","markers","ball","route","vel","ctl","cmd","meas"].forEach(function(k){L[k]=el("g",{"class":"lp-lyr","data-k":k},svg);});
  // perception: the plate outline from the fitted pose, the detected marker corners, the ball
  el("polygon",{points:pts(p.outline_px),fill:"none",stroke:COL.see,"stroke-width":3,"stroke-dasharray":"10 7"},L.outline);
  Object.keys(p.markers).forEach(function(id){var c=p.markers[id];
    el("polygon",{points:pts(c),fill:"none",stroke:"#000","stroke-width":7,opacity:.4},L.markers);
    el("polygon",{points:pts(c),fill:"none",stroke:COL.see,"stroke-width":4},L.markers);
    c.forEach(function(q){el("circle",{cx:q[0],cy:q[1],r:5,fill:COL.see,stroke:"#000","stroke-width":1.5},L.markers);});});
  el("circle",{cx:f.ball_px[0],cy:f.ball_px[1],r:21,fill:"none",stroke:"#000","stroke-width":7},L.ball);
  el("circle",{cx:f.ball_px[0],cy:f.ball_px[1],r:21,fill:"none",stroke:"#fff","stroke-width":3},L.ball);
  // planner
  el("polyline",{points:pts(f.route_px),fill:"none",stroke:COL.route,"stroke-width":5,"stroke-linejoin":"round"},L.route);
  // the ball's recorded velocity (part of the ball state): where it will be in 0.3 s at this speed
  var B2P=boardToPx(f),bm=[f.ball.x*1000,f.ball.y*1000],v0=B2P(bm[0],bm[1]),v1=B2P(bm[0]+f.ball.vx*300,bm[1]+f.ball.vy*300);
  arrow(L.vel,defs,f.ball_px,[f.ball_px[0]+v1[0]-v0[0],f.ball_px[1]+v1[1]-v0[1]],"#fff",{width:opt.thin?3.5:4});
  // controller: the three recorded commands at this spot
  ["pid","mpc","lqr"].forEach(function(c){var a=f.arrows_px[c];arrow(L.ctl,defs,a[0],far(a),COL[c],aw);});
  // arm: this run's command, and the tilt measured at the same instant
  var T=tiltToPx(f);
  arrow(L.cmd,defs,f.ball_px,far([f.ball_px,T(f.cmd_deg)]),COL.pid,aw);
  arrow(L.meas,defs,f.ball_px,far([f.ball_px,T(f.state_deg)]),"#fff",{dash:"9 7",width:opt.thin?4:5});
  return L;
}
function show(svg,keys){svg.querySelectorAll(".lp-lyr").forEach(function(g){g.classList.toggle("on",keys.indexOf(g.getAttribute("data-k"))>=0);});}

/* What perception computes, as small real pictures: a marker and the ball cut from the frame, the board
   warped to a top-down view, and the "not floor" map the ball is found in. */
function tile(parent,cap,viewBox,build){
  var fig=h("figure","lp-tile",parent),svg=el("svg",{viewBox:viewBox,role:"img","aria-label":cap.replace(/<[^>]+>/g,"")},fig);
  build(svg);h("figcaption","",fig).innerHTML=cap;return fig;
}
function perceptionTiles(parent,f,p,which,brief){
  which=which||["marker","rect","notfloor"];
  var box=h("div","lp-tiles",parent),b=p.ball,R=p.rect.size;
  function ring(svg,color){el("circle",{cx:b.rect_px[0],cy:b.rect_px[1],r:b.radius_px*1.25,fill:"none",stroke:color,"stroke-width":5},svg);}
  which.forEach(function(w){
    if(w==="marker"){var ids=Object.keys(p.markers),c=p.markers[ids[0]],xs=c.map(function(q){return q[0];}),ys=c.map(function(q){return q[1];}),
        x0=Math.min.apply(null,xs)-22,y0=Math.min.apply(null,ys)-22,s=Math.max(Math.max.apply(null,xs)-x0,Math.max.apply(null,ys)-y0)+22;
      var said=ids.length===4?"All four ArUco tags are read":NUM[ids.length]+" of the four ArUco tags are read here (three are enough)";
      tile(box,"<b>1. Markers.</b> "+said+", each corner placed to a fraction of a pixel.",[x0,y0,s,s].join(" "),function(svg){
        el("image",{href:RAW,x:0,y:0,width:f.size[0],height:f.size[1]},svg);
        el("polygon",{points:pts(c),fill:"none",stroke:COL.see,"stroke-width":1.6},svg);
        c.forEach(function(q){el("circle",{cx:q[0],cy:q[1],r:2.6,fill:COL.see,stroke:"#000","stroke-width":.7},svg);});});}
    if(w==="ball"){var q=f.ball_px;
      tile(box,"<b>The ball</b> as the camera sees it, under 40 pixels across.",[q[0]-48,q[1]-48,96,96].join(" "),function(svg){
        el("image",{href:RAW,x:0,y:0,width:f.size[0],height:f.size[1]},svg);});}
    if(w==="rect")tile(box,brief?"board, top-down":"<b>2. Board pose.</b> The corners fix where the board is, so the frame can be warped to a top-down view of the 300 mm plate.","0 0 "+R[0]+" "+R[1],function(svg){
        el("image",{href:"assets/frame/rect.jpg",x:0,y:0,width:R[0],height:R[1]},svg);});
    if(w==="notfloor")tile(box,brief?"ball found":"<b>3. Ball.</b> White means “not the floor’s colour”; blue is walls, left out. The ball is the white disc with floor around it: score "+b.score.toFixed(2)+", "+p.settings.min_score+" needed.","0 0 "+R[0]+" "+R[1],function(svg){
        el("image",{href:"assets/frame/notfloor.png",x:0,y:0,width:R[0],height:R[1]},svg);ring(svg,COL.see);});
  });
  return box;
}

function fail(box,e){box.innerHTML="";h("p","",box,"The recorded data for this frame did not load ("+e.message+").");}

return {NS:NS,COL:COL,RAW:RAW,MARKERS_MM:MARKERS_MM,FONT:FONT,el:el,h:h,fmt:fmt,mag:mag,pts:pts,load:load,homography:homography,boardToPx:boardToPx,
  tiltToPx:tiltToPx,arrow:arrow,frame:frame,show:show,perceptionTiles:perceptionTiles,fail:fail};
})();

(function(){
var L=LOOP,el=L.el,h=L.h,root=document.getElementById("c-root");if(!root)return;
var VIEW=[290,0,680,610];
/* which layers belong to each note, and where its number sits on the frame (image pixels) */
var NOTES={
 1:{name:"Camera",layers:[],pins:[[322,34]]},
 2:{name:"Perception",layers:["outline","markers","ball"],pins:[[330,500],[655,512]]},
 3:{name:"Planner",layers:["route"],pins:[[838,330]]},
 4:{name:"Controller",layers:["ctl"],pins:[[640,362]]},
 5:{name:"Arm",layers:["cmd","meas"],pins:[[676,70]]}
};
var ALL=["outline","markers","ball","route","ctl"];
var frame=document.getElementById("c-frame"),fig=document.getElementById("c-fig"),wires=document.getElementById("c-wires");
var allBtn=document.getElementById("c-all");
var notes={},pins=[],lines=[],locked=0;
root.querySelectorAll(".c-note").forEach(function(n){notes[n.getAttribute("data-n")]=n;});

function focusOn(n){
  var own=n?NOTES[n].layers:[];
  frame.querySelectorAll(".lp-lyr").forEach(function(g){var k=g.getAttribute("data-k"),mine=own.indexOf(k)>=0;
    g.classList.toggle("on",mine||(ALL.indexOf(k)>=0&&!(n===5&&k==="ctl")));
    g.classList.toggle("dim",!!n&&!mine&&!(k==="ball"&&n>=4));});
  Object.keys(notes).forEach(function(k){notes[k].classList.toggle("on",+k===n);notes[k].classList.toggle("dim",!!n&&+k!==n);});
  pins.forEach(function(p){p.el.classList.toggle("on",p.n===n);p.el.classList.toggle("dim",!!n&&p.n!==n);});
  lines.forEach(function(l){l.el.classList.toggle("dim",!!n&&l.n!==n);});
  allBtn.hidden=!locked;
}
function lock(n){locked=locked===n?0:n;focusOn(locked);}

function buildPins(){
  Object.keys(NOTES).forEach(function(k){var n=+k;NOTES[k].pins.forEach(function(p){
    var b=h("button","c-pin",fig,k);b.type="button";b.setAttribute("aria-label",k+", "+NOTES[k].name+": show this stage alone");
    b.addEventListener("click",function(){lock(n);});
    b.addEventListener("mouseenter",function(){if(!locked)focusOn(n);});
    b.addEventListener("mouseleave",function(){if(!locked)focusOn(0);});
    pins.push({n:n,el:b,at:p});});});
  Object.keys(notes).forEach(function(k){var n=+k,a=notes[k];
    a.addEventListener("click",function(e){if(!e.target.closest("a"))lock(n);});
    a.addEventListener("keydown",function(e){if(e.target===a&&(e.key==="Enter"||e.key===" ")){e.preventDefault();lock(n);}else if(e.key==="Escape"){locked=0;focusOn(0);}});
    a.addEventListener("mouseenter",function(){if(!locked)focusOn(n);});
    a.addEventListener("mouseleave",function(){if(!locked)focusOn(0);});
    a.addEventListener("focus",function(){if(!locked)focusOn(n);});
    a.addEventListener("blur",function(){if(!locked)focusOn(0);});});
  allBtn.addEventListener("click",function(){locked=0;focusOn(0);});
}
/* On wide screens the frame is cropped a little taller or narrower so its bottom edge lines up with the
   bottom of the note columns; the numbers are then put back on their spots. */
function fit(){
  var v=VIEW.slice();
  frame.setAttribute("viewBox",v.join(" "));
  var W=fig.clientWidth;
  if(getComputedStyle(wires).display!=="none"){
    var H=root.clientHeight;
    if(H>W*v[3]/v[2]+1){
      v[3]=Math.min(720,v[2]*H/W);
      if(v[2]*H/W>720){var w=Math.max(612,720*W/H);v[0]+=(v[2]-w)/2;v[2]=w;}
      frame.setAttribute("viewBox",v.join(" "));}
  }
  // the picture can be a little shorter than its box (dark bands above and below); pins follow the picture
  var h=W*v[3]/v[2],off=Math.max(0,(fig.clientHeight-h)/2);
  pins.forEach(function(p){p.el.style.left=((p.at[0]-v[0])/v[2]*100)+"%";p.el.style.top=(off+(p.at[1]-v[1])/v[3]*h)+"px";});
}
/* leader lines from each note to its first number on the frame (wide screens only) */
function drawWires(){
  fit();wires.innerHTML="";lines=[];
  if(getComputedStyle(wires).display==="none")return;
  var R=root.getBoundingClientRect();
  Object.keys(notes).forEach(function(k){var n=+k,a=notes[k].getBoundingClientRect(),left=notes[k].parentNode.getAttribute("data-side")==="left";
    var pin=pins.filter(function(p){return p.n===n;})[0].el.getBoundingClientRect();
    var x1=(left?a.right:a.left)-R.left,y1=a.top+22-R.top,x2=pin.left+pin.width/2-R.left,y2=pin.top+pin.height/2-R.top;
    lines.push({n:n,el:el("line",{x1:x1,y1:y1,x2:x2,y2:y2},wires)});});
}

L.load().then(function(d){var F=d[0],P=d[1];
  L.frame(frame,F,P,VIEW.join(" "),{thin:true,img:"assets/frame/raw_cut.webp"});
  // Controller arrows here are a sketch, not recorded commands: three arrows fanned around the route's
  // direction at the ball, to say "each controller picks its own tilt".
  (function(){var g=frame.querySelector('[data-k="ctl"]'),defs=frame.querySelector("defs"),b=F.ball_px,R=F.route_px,k=0,best=1e9;
    while(g.firstChild)g.removeChild(g.firstChild);
    R.forEach(function(q,i){var d=Math.hypot(q[0]-b[0],q[1]-b[1]);if(d<best){best=d;k=i;}});
    var q=R[Math.min(R.length-1,k+4)],th=Math.atan2(q[1]-b[1],q[0]-b[0]);
    [["mpc",0,96],["pid",-0.42,84],["lqr",0.42,68]].forEach(function(c){
      L.arrow(g,defs,b,[b[0]+c[2]*Math.cos(th+c[1]),b[1]+c[2]*Math.sin(th+c[1])],L.COL[c[0]],{width:4.5});});})();
  L.perceptionTiles(root.querySelector("[data-tiles]"),F,P,["rect","notfloor"],true);
  buildPins();focusOn(0);drawWires();
  window.addEventListener("resize",drawWires);window.addEventListener("load",drawWires);
  if(document.fonts&&document.fonts.ready)document.fonts.ready.then(drawWires);
}).catch(function(e){L.fail(root,e);});
})();
})();
