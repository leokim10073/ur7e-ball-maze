/* ---------- one chapter at a time, chosen by the URL hash ---------- */
(function(){
var ids=["home","see","plan","tilt","control","together","results","learned"];
var secs={};ids.forEach(function(id){secs[id]=document.getElementById(id);});
var links=document.querySelectorAll(".chapnav a");
document.body.classList.add("paged");
var cur=null;
function pageOf(el){while(el&&el!==document.body){if(el.id&&secs[el.id]===el)return el.id;el=el.parentElement;}return "home";}
function show(id,target){
  if(cur!==id){if(cur)secs[cur].classList.remove("cur");secs[id].classList.add("cur");cur=id;
    links.forEach(function(a){if(a.getAttribute("href")==="#"+id)a.setAttribute("aria-current","page");else a.removeAttribute("aria-current");});
    window.dispatchEvent(new Event("resize"));document.dispatchEvent(new CustomEvent("pagechange",{detail:id}));}
  if(target&&target!==secs[id]){[30,350,800].forEach(function(ms){setTimeout(function(){if(cur===id)target.scrollIntoView();},ms);});}else{window.scrollTo(0,0);}
}
function route(){var h=decodeURIComponent(location.hash.slice(1));var t=h?document.getElementById(h):null;
  if(!t){show("home",null);return;}var d=t.matches(".lstep")?t.querySelector("details"):t.closest("details");if(d)d.open=true;show(pageOf(t),t);}
window.addEventListener("hashchange",route);
document.addEventListener("keydown",function(e){if(e.altKey||e.ctrlKey||e.metaKey||e.shiftKey)return;var tg=e.target.tagName;
  if(tg==="INPUT"||tg==="TEXTAREA"||tg==="SELECT"||tg==="VIDEO")return;
  var i=ids.indexOf(cur)+(e.key==="ArrowRight"?1:e.key==="ArrowLeft"?-1:0);
  if(i!==ids.indexOf(cur)&&i>=0&&i<ids.length){e.preventDefault();location.hash="#"+ids[i];}});
window.SITE={current:function(){return cur;}};
route();
})();

/* ---------- lightbox ---------- */
(function(){var lb=document.getElementById("lb"),im=lb.querySelector("img");
document.querySelectorAll("img.zoom").forEach(function(i){i.addEventListener("click",function(){im.src=i.src;im.alt=i.alt;lb.classList.add("on");});});
lb.addEventListener("click",function(){lb.classList.remove("on");});
document.addEventListener("keydown",function(e){if(e.key==="Escape")lb.classList.remove("on");});})();

/* ---------- low-pass charts (chapter 06) ---------- */
(function(){
var D=window.LPF_DATA;if(!D)return;
var NS="http://www.w3.org/2000/svg",RAW="#7C7E77",LP="#2A7AD5";
function el(n,a,p){var e=document.createElementNS(NS,n);for(var k in a)e.setAttribute(k,a[k]);if(p)p.appendChild(e);return e;}
function tip(box){var t=document.createElement("div");t.className="tt";box.appendChild(t);return t;}
function path(xs,ys,sx,sy){return xs.map(function(x,i){return (i?"L":"M")+sx(x).toFixed(1)+" "+sy(ys[i]).toFixed(1);}).join("");}
// time series
(function(){
  var s=document.getElementById("sv-time"),box=document.getElementById("ch-time"),W=640,H=260,m={l:40,r:10,t:8,b:28};
  var lo=-4,hi=5,sx=function(t){return m.l+t/6*(W-m.l-m.r);},sy=function(v){return m.t+(hi-v)/(hi-lo)*(H-m.t-m.b);};
  [-4,-2,0,2,4].forEach(function(v){el("line",{x1:m.l,x2:W-m.r,y1:sy(v),y2:sy(v),class:"ax"},s);el("text",{x:m.l-6,y:sy(v)+4,class:"axl","text-anchor":"end"},s).textContent=v+"°";});
  [0,1,2,3,4,5,6].forEach(function(t){el("text",{x:sx(t),y:H-8,class:"axl","text-anchor":"middle"},s).textContent=t+" s";});
  el("path",{d:path(D.t,D.raw,sx,sy),fill:"none",stroke:RAW,"stroke-width":2,"stroke-linejoin":"round"},s);
  el("path",{d:path(D.t,D.lp,sx,sy),fill:"none",stroke:LP,"stroke-width":2,"stroke-linejoin":"round"},s);
  var cx=el("line",{y1:m.t,y2:H-m.b,stroke:"#10233F","stroke-width":1,opacity:0},s);
  var d1=el("circle",{r:4,fill:RAW,stroke:"#FFF","stroke-width":2,opacity:0},s),d2=el("circle",{r:4,fill:LP,stroke:"#FFF","stroke-width":2,opacity:0},s);
  var tt=tip(box),hit=el("rect",{x:m.l,y:m.t,width:W-m.l-m.r,height:H-m.t-m.b,fill:"transparent"},s);
  function mv(e){var r=s.getBoundingClientRect(),x=(e.clientX-r.left)/r.width*W,t=(x-m.l)/(W-m.l-m.r)*6;
    var i=Math.max(0,Math.min(D.t.length-1,Math.round(t*60)));x=sx(D.t[i]);
    cx.setAttribute("x1",x);cx.setAttribute("x2",x);cx.setAttribute("opacity",.35);
    d1.setAttribute("cx",x);d1.setAttribute("cy",sy(D.raw[i]));d2.setAttribute("cx",x);d2.setAttribute("cy",sy(D.lp[i]));d1.setAttribute("opacity",1);d2.setAttribute("opacity",1);
    tt.innerHTML=D.t[i].toFixed(2)+" s<br>recorded "+D.raw[i].toFixed(2)+"°<br>low-passed "+D.lp[i].toFixed(2)+"°";
    var px=x/W*r.width+12;tt.style.left=Math.min(px,r.width-150)+"px";tt.style.top="40px";tt.style.opacity=1;}
  hit.addEventListener("pointermove",mv);hit.addEventListener("pointerleave",function(){tt.style.opacity=0;cx.setAttribute("opacity",0);d1.setAttribute("opacity",0);d2.setAttribute("opacity",0);});
})();
// spectrum, log y
(function(){
  var s=document.getElementById("sv-psd"),box=document.getElementById("ch-psd"),W=440,H=260,m={l:44,r:10,t:8,b:28};
  var f=D.f,ymin=-4,ymax=0,sx=function(x){return m.l+x/30*(W-m.l-m.r);},sy=function(v){var l=Math.log10(Math.max(v,1e-4));return m.t+(ymax-l)/(ymax-ymin)*(H-m.t-m.b);};
  el("rect",{x:sx(0.5),width:sx(3)-sx(0.5),y:m.t,height:H-m.t-m.b,fill:"#2FC9D6",opacity:.16},s);
  el("rect",{x:sx(6),width:sx(12)-sx(6),y:m.t,height:H-m.t-m.b,fill:"#E9B93A",opacity:.22},s);
  el("text",{x:sx(1.75),y:m.t+14,class:"axl","text-anchor":"middle"},s).textContent="steering";
  el("text",{x:sx(9),y:m.t+14,class:"axl","text-anchor":"middle"},s).textContent="shake band";
  [-4,-3,-2,-1,0].forEach(function(p){el("line",{x1:m.l,x2:W-m.r,y1:sy(Math.pow(10,p)),y2:sy(Math.pow(10,p)),class:"ax"},s);el("text",{x:m.l-6,y:sy(Math.pow(10,p))+4,class:"axl","text-anchor":"end"},s).textContent="1e"+p;});
  [0,5,10,15,20,25,30].forEach(function(x){el("text",{x:sx(x),y:H-8,class:"axl","text-anchor":"middle"},s).textContent=x+(x===30?" Hz":"");});
  var a=f.slice(1),r1=D.praw.slice(1),r2=D.plp.slice(1);
  el("path",{d:path(a,r1,sx,sy),fill:"none",stroke:RAW,"stroke-width":2},s);
  el("path",{d:path(a,r2,sx,sy),fill:"none",stroke:LP,"stroke-width":2},s);
  var tt=tip(box),cx=el("line",{y1:m.t,y2:H-m.b,stroke:"#10233F",opacity:0},s),hit=el("rect",{x:m.l,y:m.t,width:W-m.l-m.r,height:H-m.t-m.b,fill:"transparent"},s);
  hit.addEventListener("pointermove",function(e){var r=s.getBoundingClientRect(),x=(e.clientX-r.left)/r.width*W,fx=(x-m.l)/(W-m.l-m.r)*30;
    var i=1,b=1e9;f.forEach(function(v,k){if(k&&Math.abs(v-fx)<b){b=Math.abs(v-fx);i=k;}});x=sx(f[i]);
    cx.setAttribute("x1",x);cx.setAttribute("x2",x);cx.setAttribute("opacity",.35);
    tt.innerHTML=f[i].toFixed(1)+" Hz<br>recorded "+D.praw[i].toExponential(1)+"<br>low-passed "+D.plp[i].toExponential(1)+"<br><span style='opacity:.7'>rad/s per √Hz</span>";
    tt.style.left=Math.min(x/W*r.width+12,r.width-150)+"px";tt.style.top="40px";tt.style.opacity=1;});
  hit.addEventListener("pointerleave",function(){tt.style.opacity=0;cx.setAttribute("opacity",0);});
})();
})();

/* ---------- fit each display equation to its line instead of scrolling ---------- */
(function(){function fit(){document.querySelectorAll(".disp").forEach(function(d){var m=d.querySelector("math"),n=d.querySelector(".no");if(!m)return;m.style.fontSize="";var narrow=window.innerWidth<=600,avail=d.clientWidth-(n&&!narrow?n.offsetWidth+18:0),need=m.scrollWidth;if(need>avail&&avail>0){m.style.fontSize=(1.14*Math.max(avail/need,0.4)).toFixed(3)+"em";}});}window.addEventListener("load",fit);window.addEventListener("resize",fit);if(document.readyState!=="loading")fit();})();

// overview: switch a maze card between its photo and its map
document.addEventListener('click', e => {
  const b = e.target.closest('.mzseg button'); if (!b) return;
  const fig = b.closest('.mazepair'); fig.dataset.v = b.dataset.v;
  b.parentElement.querySelectorAll('button').forEach(x => x.setAttribute('aria-pressed', x === b));
});

// the current chapter's back/next links, shown in the navy footer
(function(){
  var slot = document.querySelector('footer .fpager'); if (!slot) return;
  function sync(){
    var s = document.querySelector('main>section.cur'), p = s && s.querySelector('.pager');
    slot.innerHTML = p ? p.innerHTML : '';
  }
  document.addEventListener('pagechange', sync); sync();
})();
