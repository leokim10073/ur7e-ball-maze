/* Chapter 05: the same L2 corner taken by PID, LQR and MPC. One slider sets a point of the route; every clip
   and plot moves to where its run was at that point. Data: assets/corner/series.json (website/tools). */
(function(){
var NS="http://www.w3.org/2000/svg";
var box=document.getElementById("corner-box");if(!box)return;
var C=["pid","lqr","mpc"],NAME={pid:"PID",lqr:"LQR",mpc:"MPC"},COL={pid:"#2A7AD5",lqr:"#EE6F2D",mpc:"#0FA985"};
var clipsEl=document.getElementById("cn-clips"),range=document.getElementById("cn-s"),out=document.getElementById("cn-out"),
    plotsEl=document.getElementById("cn-plots"),notesEl=document.getElementById("cn-notes"),srcEl=document.getElementById("cn-src"),
    playBtn=document.getElementById("cn-play"),measBox=document.getElementById("cn-meas");
var S,F,src="robot",idx=0,panels={},cursors=[],playing=false,last=0;
function el(n,a,p){var e=document.createElementNS(NS,n);for(var k in a)e.setAttribute(k,a[k]);if(p)p.appendChild(e);return e;}
function h(tag,cls,p){var e=document.createElement(tag);if(cls)e.className=cls;if(p)p.appendChild(e);return e;}
// Robot folders end in the run number (from 1); sim folders in a 0-based index, shown from 1 like the README.
function runNo(name,zeroBased){var m=name.match(/_(\d+)$/);return m?String(+m[1]+(zeroBased?1:0)):name;}
function mmOf(i){return Math.round((S.grid_s[i]-S.grid_s[0])*1000);}
function idxOfS(s){var g=S.grid_s,best=0;for(var i=1;i<g.length;i++)if(Math.abs(g[i]-s)<Math.abs(g[best]-s))best=i;return best;}

/* board mm -> overhead image px, fitted to the home-page frame's route (same camera, same day) */
function affine(mm,px){var A=[[0,0,0],[0,0,0],[0,0,0]],bu=[0,0,0],bv=[0,0,0];
  mm.forEach(function(p,k){var r=[p[0],p[1],1];for(var i=0;i<3;i++){for(var j=0;j<3;j++)A[i][j]+=r[i]*r[j];bu[i]+=r[i]*px[k][0];bv[i]+=r[i]*px[k][1];}});
  function solve(M,b){M=M.map(function(r,i){return r.concat([b[i]]);});
    for(var c=0;c<3;c++){var p=c;for(var r=c+1;r<3;r++)if(Math.abs(M[r][c])>Math.abs(M[p][c]))p=r;var t=M[c];M[c]=M[p];M[p]=t;
      for(r=0;r<3;r++)if(r!==c){var f=M[r][c]/M[c][c];for(var j=c;j<4;j++)M[r][j]-=f*M[c][j];}}
    return M.map(function(r,i){return r[3]/r[i];});}
  var u=solve(A,bu),v=solve(A,bv);
  return {f:function(x,y){return [u[0]*x+u[1]*y+u[2],v[0]*x+v[1]*y+v[2]];},scale:Math.sqrt(Math.abs(u[0]*v[1]-u[1]*v[0]))};}

function buildPanels(){
  clipsEl.innerHTML="";panels={};
  var cr=S.crop;clipsEl.style.setProperty("--ar",cr.w+"/"+cr.h);
  C.forEach(function(c){
    var tr=S[src][c],fig=h("figure","clip",clipsEl),vid=h("div","vid",fig),P={tr:tr,fig:fig};
    if(tr.clip){
      var img=h("img","",vid);img.src="assets/corner/"+tr.clip.replace(".mp4",".jpg");img.alt="";
      var v=h("video","",vid);v.muted=true;v.playsInline=true;v.preload="auto";
      v.setAttribute("aria-label",NAME[c]+" run, overhead camera, cropped to the corner");
      function missing(){fig.classList.add("missing");v.style.display="none";}
      v.addEventListener("error",missing);
      // Loaded whole (each clip is under 1 MB) so seeking works on any static server, with or without range requests.
      fetch("assets/corner/"+tr.clip,{cache:"no-cache"}).then(function(r){if(!r.ok)throw new Error(r.status);return r.blob();})
        .then(function(b){v.src=URL.createObjectURL(b);}).catch(missing);
      v.addEventListener("loadeddata",function(){seekPanel(P);});
      h("span","miss",vid).textContent="Clip missing";P.video=v;
    }else{P.map=mapPanel(vid,tr,c);}
    var cap=h("figcaption","",fig);var bar=h("i","bar",cap);bar.style.background=COL[c];
    h("b","",cap).textContent=NAME[c];
    h("span","",cap).textContent="run "+runNo(tr.run,src==="sim")+", "+(tr.t[tr.t.length-1]-tr.t[0]).toFixed(1)+" s for the corner";
    panels[c]=P;
  });
}

function mapPanel(parent,tr,c){
  var cr=S.crop,L=window.MAZE_DATA.levels.L2,T=affine(L.route,F.route_px);
  var s=el("svg",{viewBox:cr.x+" "+cr.y+" "+cr.w+" "+cr.h,role:"img","aria-label":NAME[c]+" ball path in MuJoCo, drawn on the CAD map"},parent);
  s.style.cssText="position:absolute;inset:0;width:100%;height:100%;background:#E9B93A";
  L.walls.forEach(function(w){var q=[[w[0],w[1]],[w[3],w[1]],[w[3],w[4]],[w[0],w[4]]].map(function(p){return T.f(p[0],p[1]).join(",");});
    el("polygon",{points:q.join(" "),fill:"#1E1E1C"},s);});
  el("polyline",{points:L.route.map(function(p){return T.f(p[0],p[1]).join(",");}).join(" "),fill:"none",stroke:"#2FC9D6","stroke-width":2.5},s);
  var trail=el("polyline",{fill:"none",stroke:"#F2D22E","stroke-width":3,"stroke-linejoin":"round"},s);
  var ball=el("circle",{r:12.5*T.scale,fill:"#111",stroke:"#3CC83C","stroke-width":2.5},s);
  return {T:T,trail:trail,ball:ball};
}

function seekPanel(P){
  var tr=P.tr;
  if(P.video&&P.video.readyState>=1){var tgt=Math.max(0,tr.video_t[idx]-(tr.clip_t0||0));
    if(Math.abs(P.video.currentTime-tgt)>0.008)P.video.currentTime=Math.min(tgt,Math.max(0,P.video.duration-0.02));}
  if(P.map){var t=tr.t[idx],pts=[];
    for(var i=0;i<=idx;i++)if(tr.t[i]>=t-2)pts.push(P.map.T.f(tr.x[i],tr.y[i]).join(","));
    P.map.trail.setAttribute("points",pts.join(" "));
    var b=P.map.T.f(tr.x[idx],tr.y[idx]);P.map.ball.setAttribute("cx",b[0]);P.map.ball.setAttribute("cy",b[1]);}
}

var PLOTS=[
  {key:["cross_mm"],title:"Distance from the route (mm, left of travel is positive)",unit:" mm"},
  {key:["speed"],title:"Ball speed (m/s)",unit:" m/s",dec:2},
  {key:["cmd_across_deg","state_across_deg"],title:"Tilt across the route (°): commanded solid, measured dashed",unit:"°"},
  {key:["cmd_along_deg","state_along_deg"],title:"Tilt along the route (°), positive speeds the ball up",unit:"°"}];
function buildPlots(){
  plotsEl.innerHTML="";cursors=[];
  // viewBox width follows the real width, so labels stay 12 px on a phone instead of shrinking with the chart
  var W=Math.max(320,Math.min(1000,Math.round(plotsEl.clientWidth||1000))),H=W<600?170:150,m={l:46,r:10,t:10,b:22},n=S.grid_s.length;
  var sx=function(i){return m.l+i/(n-1)*(W-m.l-m.r);};
  PLOTS.forEach(function(P){
    var wrap=h("div","plot",plotsEl);h("div","ttl",wrap).textContent=P.title;
    var s=el("svg",{viewBox:"0 0 "+W+" "+H,role:"img","aria-label":P.title},wrap);
    var vals=[];C.forEach(function(c){P.key.forEach(function(k){vals=vals.concat(S[src][c][k]);});});
    var lo=Math.min(0,Math.min.apply(null,vals)),hi=Math.max(0,Math.max.apply(null,vals)),pad=(hi-lo)*0.08||1;lo-=pad;hi+=pad;
    var sy=function(v){return m.t+(hi-v)/(hi-lo)*(H-m.t-m.b);};
    el("line",{"class":"zero",x1:m.l,x2:W-m.r,y1:sy(0),y2:sy(0)},s);
    [lo+pad,hi-pad].forEach(function(v){var t=el("text",{x:m.l-6,y:sy(v)+4,"text-anchor":"end"},s);t.textContent=v.toFixed(P.dec||0);});
    for(var mm=0;mm<=250;mm+=50){var i=Math.round(mm/250*(n-1));el("line",{"class":"ax",x1:sx(i),x2:sx(i),y1:m.t,y2:H-m.b},s);
      var t=el("text",{x:sx(i),y:H-5,"text-anchor":"middle"},s);t.textContent=mm+" mm";}
    C.forEach(function(c){P.key.forEach(function(k,j){var ys=S[src][c][k];
      el("polyline",{"class":j?"meas":"cmd",stroke:COL[c],points:ys.map(function(v,i){return sx(i).toFixed(1)+","+sy(v).toFixed(1);}).join(" ")},s);});});
    var cur=el("line",{"class":"cur",y1:m.t,y2:H-m.b},s);cursors.push({line:cur,sx:sx});
    function pick(e){var r=s.getBoundingClientRect(),x=(e.clientX-r.left)/r.width*W;seek(S.grid_s[Math.max(0,Math.min(n-1,Math.round((x-m.l)/(W-m.l-m.r)*(n-1))))]);}
    s.addEventListener("pointerdown",function(e){pick(e);s.setPointerCapture(e.pointerId);});
    s.addEventListener("pointermove",function(e){if(e.buttons)pick(e);});
  });
  plotsEl.classList.toggle("no-meas",!measBox.checked);
  var mb=document.getElementById("cn-more");if(mb)plotsEl.classList.toggle("more",mb.checked);
}

function buildNotes(){
  // one row per controller, computed from the same series the plots draw
  notesEl.innerHTML="";
  var t=h("table","tgt cntab",notesEl),hd=h("tr","",h("thead","",t));
  ["","Time for the corner","Worst miss from the route","Slowest speed"].forEach(function(x,i){var th=h("th",i?"n":"",hd);th.textContent=x;});
  var tb=h("tbody","",t),rows=C.map(function(c){var tr=S[src][c],wi=0,ms=Infinity;
    tr.cross_mm.forEach(function(v,i){if(v!=null&&Math.abs(v)>Math.abs(tr.cross_mm[wi]))wi=i;});
    tr.speed.forEach(function(v){if(v!=null&&v<ms)ms=v;});
    return {c:c,time:tr.t[tr.t.length-1]-tr.t[0],miss:Math.abs(tr.cross_mm[wi]),wi:wi,ms:ms};});
  function best(k){return Math.min.apply(null,rows.map(function(r){return r[k];}));}
  var bt=best("time"),bm=best("miss");
  rows.forEach(function(r){var tr=h("tr","",tb),a=h("td","",tr);a.innerHTML='<b style="color:'+COL[r.c]+'">'+NAME[r.c]+"</b>";
    var c1=h("td","n",tr);c1.innerHTML=(r.time===bt?"<mark>":"")+r.time.toFixed(1)+" s"+(r.time===bt?"</mark>":"");
    var c2=h("td","n",tr),b=h("button","",c2);b.type="button";b.title="Move the slider to this point";
    b.innerHTML=(r.miss===bm?"<mark>":"")+r.miss.toFixed(0)+" mm"+(r.miss===bm?"</mark>":"")+' <span>at '+mmOf(r.wi)+" mm</span>";
    b.addEventListener("click",function(){seek(S.grid_s[r.wi]);});
    h("td","n",tr).textContent=r.ms.toFixed(2)+" m/s";});
}

function render(){
  var n=S.grid_s.length;range.value=Math.round(idx/(n-1)*1000);
  out.textContent=mmOf(idx)+" mm into the corner";
  cursors.forEach(function(c){var x=c.sx(idx);c.line.setAttribute("x1",x);c.line.setAttribute("x2",x);});
  C.forEach(function(c){seekPanel(panels[c]);});
}
function seek(s,newSrc){if(newSrc&&newSrc!==src)setSrc(newSrc);idx=idxOfS(s);render();}
function setSrc(v){src=v;box.querySelectorAll("[data-src]").forEach(function(b){b.setAttribute("aria-pressed",b.getAttribute("data-src")===v?"true":"false");});
  srcEl.textContent=v==="robot"?"Robot record runs, overhead camera.":
    "MuJoCo runs, same code as the robot runs; ball paths from the sim's recorded states, drawn on the CAD map.";
  buildPanels();buildPlots();buildNotes();render();}

var ps=0;  // position while playing, kept continuous so rounding to the grid does not change the pace
function tick(ts){if(!playing)return;var dt=last?Math.min((ts-last)/1000,0.1):0;last=ts;
  var sp=C.map(function(c){var a=S[src][c].speed;return a.reduce(function(p,q){return p+q;},0)/a.length;}).sort()[1];
  ps+=sp*dt*0.5;var end=S.grid_s[S.grid_s.length-1];
  if(ps>=end){seek(end);stop();return;}
  idx=idxOfS(ps);render();requestAnimationFrame(tick);}
function stop(){playing=false;playBtn.textContent="Play";}
playBtn.addEventListener("click",function(){if(playing){stop();return;}if(idx>=S.grid_s.length-1)idx=0;ps=S.grid_s[idx];playing=true;last=0;playBtn.textContent="Pause";requestAnimationFrame(tick);});
range.addEventListener("input",function(){stop();idx=Math.round(range.value/1000*(S.grid_s.length-1));render();});
var rz=null,lastW=0;window.addEventListener("resize",function(){clearTimeout(rz);rz=setTimeout(function(){if(!S||plotsEl.clientWidth===lastW||!plotsEl.clientWidth)return;lastW=plotsEl.clientWidth;buildPlots();render();},150);});
measBox.addEventListener("change",function(){plotsEl.classList.toggle("no-meas",!measBox.checked);});
var moreBox=document.getElementById("cn-more");function setMore(){if(!moreBox)return;plotsEl.classList.toggle("more",moreBox.checked);box.classList.toggle("more",moreBox.checked);}
if(moreBox){moreBox.addEventListener("change",setMore);}
box.querySelectorAll("[data-src]").forEach(function(b){b.addEventListener("click",function(){stop();setSrc(b.getAttribute("data-src"));});});

Promise.all(["assets/corner/series.json","assets/frame/frame.json"].map(function(u){return fetch(u).then(function(r){if(!r.ok)throw new Error(u);return r.json();});}))
.then(function(r){S=r[0];F=r[1];setSrc("robot");window.CORNER={seek:seek};})
.catch(function(){box.innerHTML="<p>The corner data (assets/corner/series.json) did not load, so this comparison cannot be shown. The rest of the chapter does not depend on it.</p>";});
})();
