/* Shared by the three "one frame, once around the loop" demos. Everything drawn comes from recorded data:
   ../assets/frame/frame.json (the frame and its recorded values), assets/perception.json (the repo's perception
   code run offline on that frame, plus the MuJoCo PID run at the same point of the route; build_perception.py). */
window.LOOP=(function(){
var NS="http://www.w3.org/2000/svg";
var COL={pid:"#2A7AD5",lqr:"#EE6F2D",mpc:"#0FA985",route:"#2FC9D6",maze:"#E9B93A",see:"#FF3D9A",ink:"#10233F",mute:"#506079",rule:"#C3CEDB"};
var RAW="../assets/frame/raw.jpg";
var MARKERS_MM=[[-121,179],[121,179],[121,-179],[-121,-179]]; // ids 0..3, board frame (perception.yaml)
var FONT="Archivo,Arial,sans-serif";
var NUM=["None","One","Two","Three","Four"];

function el(n,a,p){var e=document.createElementNS(NS,n);for(var k in a)e.setAttribute(k,a[k]);if(p)p.appendChild(e);return e;}
function h(tag,cls,p,text){var e=document.createElement(tag);if(cls)e.className=cls;if(text!=null)e.textContent=text;if(p)p.appendChild(e);return e;}
function fmt(v,d){var s=Math.abs(v).toFixed(d||0);return (v<0&&+s!==0?"−":"")+s;}
function mag(v){return Math.hypot(v[0],v[1]);}
function pts(a){return a.map(function(p){return p[0].toFixed(1)+","+p[1].toFixed(1);}).join(" ");}

function load(extra){
  var urls=["../assets/frame/frame.json","assets/perception.json"].concat(extra||[]);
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
  el("image",{href:RAW,x:0,y:0,width:f.size[0],height:f.size[1]},svg);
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

/* Commanded (solid) against measured (dashed) tilt, one second either side of the frame. */
function lagChart(svg,g,color,opt){
  opt=opt||{};var stack=!!opt.stack,W=opt.W||(stack?340:640),ph=stack?96:opt.W?130:150,H=stack?ph*2:ph,m={l:34,r:8,t:18,b:22};
  svg.setAttribute("viewBox","0 0 "+W+" "+H);
  var all=g.cmd_x.concat(g.cmd_y,g.state_x,g.state_y),lim=Math.max(1,Math.ceil(Math.max.apply(null,all.map(Math.abs))));
  var half=stack?W-m.l-m.r:(W-m.l-m.r-24)/2;
  ["x","y"].forEach(function(ax,k){
    var x0=m.l+(stack?0:k*(half+24)),y0=stack?k*ph:0;
    var sx=function(t){return x0+(t+1)/2*half;},sy=function(v){return y0+m.t+(1-(v+lim)/(2*lim))*(ph-m.t-m.b);};
    el("line",{x1:x0,x2:x0+half,y1:sy(0),y2:sy(0),stroke:COL.rule},svg);
    el("line",{x1:sx(0),x2:sx(0),y1:y0+m.t,y2:y0+ph-m.b,stroke:COL.ink,"stroke-dasharray":"2 3"},svg);
    el("text",{x:x0,y:y0+12,"font-family":FONT,"font-size":13,"font-weight":600,fill:COL.ink},svg).textContent="Tilt "+ax+" (°)";
    [-lim,lim].forEach(function(v){el("text",{x:x0-6,y:sy(v)+4,"text-anchor":"end","font-family":FONT,"font-size":11,fill:COL.mute},svg).textContent=fmt(v,0);});
    [-1,0,1].forEach(function(v){el("text",{x:sx(v),y:y0+ph-6,"text-anchor":v<0?"start":v>0?"end":"middle","font-family":FONT,"font-size":11,fill:COL.mute},svg).textContent=(v>0?"+":v<0?"−":"")+Math.abs(v)+" s";});
    function line(ys,a){a.points=g.t.map(function(t,i){return sx(t).toFixed(1)+","+sy(ys[i]).toFixed(1);}).join(" ");a.fill="none";el("polyline",a,svg);}
    line(g["cmd_"+ax],{stroke:color,"stroke-width":2});
    line(g["state_"+ax],{stroke:COL.ink,"stroke-width":1.4,"stroke-dasharray":"4 3"});
  });
}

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
        el("image",{href:"assets/rect.jpg",x:0,y:0,width:R[0],height:R[1]},svg);});
    if(w==="notfloor")tile(box,brief?"ball found":"<b>3. Ball.</b> White means “not the floor’s colour”; blue is walls, left out. The ball is the white disc with floor around it: score "+b.score.toFixed(2)+", "+p.settings.min_score+" needed.","0 0 "+R[0]+" "+R[1],function(svg){
        el("image",{href:"assets/notfloor.png",x:0,y:0,width:R[0],height:R[1]},svg);ring(svg,COL.see);});
  });
  return box;
}

/* Values of this frame, ready for text. */
function values(f,p){
  return {frame:f.bag_image_index,t:f.t.toFixed(2),
    ball:"x = "+fmt(f.ball.x*1000)+" mm, y = "+fmt(f.ball.y*1000)+" mm",
    speed:Math.hypot(f.ball.vx,f.ball.vy).toFixed(2)+" m/s",
    vel:"vx = "+fmt(f.ball.vx,2)+", vy = "+fmt(f.ball.vy,2)+" m/s",
    pid:mag(f.cmd_deg).toFixed(1)+"°",lqr:mag(f.others.lqr.cmd_deg).toFixed(1)+"°",mpc:mag(f.others.mpc.cmd_deg).toFixed(1)+"°",
    meas:mag(f.state_deg).toFixed(1)+"°",reproj:p.reprojection_px.toFixed(1)+" px",score:p.ball.score.toFixed(2),
    rerun:p.ball_minus_recorded_mm.toFixed(1)+" mm",nmark:NUM[Object.keys(p.markers).length].toLowerCase()};
}
function fill(root,v){root.querySelectorAll("[data-f]").forEach(function(s){var k=s.getAttribute("data-f");if(k in v)s.textContent=v[k];});}
function fail(box,e){box.innerHTML="";h("p","",box,"The recorded data for this frame did not load ("+e.message+"). Serve the site from website/ and open /v3/demo/.");}

return {NS:NS,COL:COL,RAW:RAW,MARKERS_MM:MARKERS_MM,FONT:FONT,el:el,h:h,fmt:fmt,mag:mag,pts:pts,load:load,homography:homography,boardToPx:boardToPx,
  tiltToPx:tiltToPx,arrow:arrow,frame:frame,show:show,lagChart:lagChart,perceptionTiles:perceptionTiles,values:values,fill:fill,fail:fail};
})();
