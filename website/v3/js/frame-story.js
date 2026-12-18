/* Home page: one recorded camera frame, with the recorded values of that moment added one layer per step
   as you scroll. Everything drawn comes from assets/frame/frame.json (website/tools/build_frame.py). */
(function(){
var NS="http://www.w3.org/2000/svg";
var story=document.getElementById("story");if(!story)return;
var svg=document.getElementById("fs-svg"),lagBox=document.getElementById("fs-lag"),lagSvg=document.getElementById("fs-lag-svg");
var COL={pid:"#2A7AD5",lqr:"#EE6F2D",mpc:"#0FA985",route:"#2FC9D6",maze:"#E9B93A"};
var STEPS=["camera","perception","planner","controller","tilt"];
function el(n,a,p){var e=document.createElementNS(NS,n);for(var k in a)e.setAttribute(k,a[k]);if(p)p.appendChild(e);return e;}
function fmt(v,d){return (v<0?"−":"")+Math.abs(v).toFixed(d);}
function mag(v){return Math.hypot(v[0],v[1]);}

function layers(f){
  var L={};STEPS.forEach(function(s,i){L[s]=el("g",{"class":"lyr","data-k":i},svg);});
  // perception: markers and ball
  f.markers_px.forEach(function(p){el("circle",{cx:p[0],cy:p[1],r:26,fill:"none",stroke:COL.maze,"stroke-width":5},L.perception);});
  el("circle",{cx:f.ball_px[0],cy:f.ball_px[1],r:21,fill:"none",stroke:"#000","stroke-width":7},L.perception);
  el("circle",{cx:f.ball_px[0],cy:f.ball_px[1],r:21,fill:"none",stroke:"#fff","stroke-width":3},L.perception);
  // planner: the route
  el("polyline",{points:f.route_px.map(function(p){return p.join(",");}).join(" "),fill:"none",stroke:COL.route,"stroke-width":5,"stroke-linejoin":"round"},L.planner);
  // controller: one arrow per controller, from this ball
  var defs=el("defs",{},svg);
  ["pid","lqr","mpc"].forEach(function(c){
    var m=el("marker",{id:"fs-ah-"+c,viewBox:"0 0 10 10",refX:8,refY:5,markerWidth:4,markerHeight:4,orient:"auto"},defs);
    el("path",{d:"M0,0L10,5L0,10z",fill:COL[c]},m);
    var a=f.arrows_px[c];
    el("line",{x1:a[0][0],y1:a[0][1],x2:a[1][0],y2:a[1][1],stroke:"#000","stroke-width":10,"stroke-linecap":"round",opacity:.35},L.controller);
    el("line",{x1:a[0][0],y1:a[0][1],x2:a[1][0],y2:a[1][1],stroke:COL[c],"stroke-width":6,"stroke-linecap":"round","marker-end":"url(#fs-ah-"+c+")"},L.controller);
  });
  return L;
}

function lagChart(f){
  var g=f.lag,W=640,H=150,m={l:40,r:8,t:18,b:24},half=(W-m.l-m.r-24)/2;
  var all=g.cmd_x.concat(g.cmd_y,g.state_x,g.state_y),lim=Math.max(1,Math.ceil(Math.max.apply(null,all.map(Math.abs))));
  [["x",0],["y",1]].forEach(function(ax,k){
    var x0=m.l+k*(half+24),sx=function(t){return x0+(t+1)/2*half;},sy=function(v){return m.t+(1-(v+lim)/(2*lim))*(H-m.t-m.b);};
    el("line",{x1:x0,x2:x0+half,y1:sy(0),y2:sy(0),stroke:"#C3CEDB"},lagSvg);
    el("line",{x1:sx(0),x2:sx(0),y1:m.t,y2:H-m.b,stroke:"#10233F","stroke-dasharray":"2 3"},lagSvg);
    var lbl=el("text",{x:x0,y:12,"font-family":"Archivo,Arial,sans-serif","font-size":13,"font-weight":600,fill:"#10233F"},lagSvg);lbl.textContent="Tilt "+ax[0]+" (°)";
    [-lim,lim].forEach(function(v){var t=el("text",{x:x0-6,y:sy(v)+4,"text-anchor":"end","font-family":"Archivo,Arial,sans-serif","font-size":11,fill:"#506079"},lagSvg);t.textContent=v;});
    [-1,0,1].forEach(function(v){var t=el("text",{x:sx(v),y:H-6,"text-anchor":"middle","font-family":"Archivo,Arial,sans-serif","font-size":11,fill:"#506079"},lagSvg);t.textContent=(v>0?"+":"")+v+" s";});
    function line(ys,attrs){el("polyline",Object.assign({points:g.t.map(function(t,i){return sx(t).toFixed(1)+","+sy(ys[i]).toFixed(1);}).join(" "),fill:"none"},attrs),lagSvg);}
    line(g["cmd_"+ax[0]],{stroke:COL.pid,"stroke-width":2});
    line(g["state_"+ax[0]],{stroke:"#10233F","stroke-width":1.4,"stroke-dasharray":"4 3"});
  });
}

function fill(f){
  var v={bag_image_index:f.bag_image_index,t:f.t.toFixed(2),
    ball_mm:"x = "+fmt(f.ball.x*1000,0)+" mm, y = "+fmt(f.ball.y*1000,0)+" mm",
    speed:Math.hypot(f.ball.vx,f.ball.vy).toFixed(2)+" m/s",
    cmd_pid:mag(f.cmd_deg).toFixed(1)+"°",cmd_lqr:mag(f.others.lqr.cmd_deg).toFixed(1)+"°",cmd_mpc:mag(f.others.mpc.cmd_deg).toFixed(1)+"°"};
  story.querySelectorAll("[data-f]").forEach(function(s){var k=s.getAttribute("data-f");if(k in v)s.textContent=v[k];});
}

function setStep(i){
  svg.querySelectorAll(".lyr").forEach(function(g){g.classList.toggle("on",+g.getAttribute("data-k")<=i);});
  lagBox.classList.toggle("on",i>=4);
  document.dispatchEvent(new CustomEvent("loop:block",{detail:STEPS[i]}));
}

fetch("assets/frame/frame.json").then(function(r){if(!r.ok)throw new Error(r.status);return r.json();}).then(function(f){
  layers(f);lagChart(f);fill(f);
  var steps=[].slice.call(story.querySelectorAll(".step"));
  if(!("IntersectionObserver" in window)){story.classList.add("flat");setStep(4);return;}
  var io=new IntersectionObserver(function(es){es.forEach(function(e){if(e.isIntersecting)setStep(steps.indexOf(e.target));});},{rootMargin:"-45% 0px -45% 0px"});
  steps.forEach(function(s){io.observe(s);});
  setStep(0);
  var to=document.getElementById("fs-to-corner");
  if(to)to.addEventListener("click",function(){setTimeout(function(){if(window.CORNER)window.CORNER.seek(f.s,"robot");},450);});
}).catch(function(){
  story.classList.add("flat");
  document.getElementById("fs-cap").textContent="The recorded values for this frame did not load; the image above is the raw camera frame.";
});
})();
