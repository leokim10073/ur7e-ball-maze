/* ---------- a small UR7e, side view, in the top bar ----------
   Posed as in our lab photo, seen from the other side: the upper arm almost upright, the forearm
   coming back down, and the wrist turning the Hand-E level so it reaches in from the left and holds
   the gold marker of the open chapter by its left end, fingers above and below, the way it holds
   the maze by its tab. Open another chapter and it carries the marker there, and keeps holding it. */
(function(){
var top=document.querySelector(".top"),nav=document.querySelector(".chapnav");
if(!top||!nav||!window.requestAnimationFrame)return;
var NS="http://www.w3.org/2000/svg";
function el(n,a,p){var e=document.createElementNS(NS,n);for(var k in a)e.setAttribute(k,a[k]);if(p)p.appendChild(e);return e;}

/* geometry, px. Chain from the grasp point G (on the marker) back to the base:
   G ← gripper (GR) ← wrist 3 ← (W23) wrist 2 ← (W12, down) wrist 1 ← forearm L2 ← elbow ← upper arm L1 ← shoulder S */
var L1=18,L2=20;          // upper arm, forearm: the upper arm leans about 55°
var W12=6,W23=4,GR=8;     // wrist 1 → 2 (up), wrist 2 → 3 (right), wrist 3 → grasp point (right)
var OFF=24;               // shoulder sits this far left of wrist 1
var BASE=9;               // the UR base: shoulder height above the bottom of the bar

var rig=document.createElement("div");rig.className="navarm";rig.setAttribute("aria-hidden","true");
var svg=el("svg",{},null);rig.appendChild(svg);
var bar=document.createElement("div");bar.className="navarm-bar";rig.appendChild(bar);
top.appendChild(rig);
document.body.classList.add("has-navarm");

var gArm=el("g",{},svg);                              // the whole arm, in its own frame: base at (0,0), scaled by K
var gBase=el("g",{},gArm);
el("rect",{x:-5,y:-BASE+2,width:10,height:BASE-2,rx:1.5,"class":"na-urbase"},gBase);   // the UR base, on the bottom of the bar
var lUp=el("rect",{"class":"na-link",rx:2.6,height:5.2},gArm);
var lFo=el("rect",{"class":"na-link",rx:2.3,height:4.6},gArm);
var lW1=el("rect",{"class":"na-link",rx:1.8,height:3.6},gArm);
var lW2=el("rect",{"class":"na-link",rx:1.8,height:3.6},gArm);
function joint(r){var g=el("g",{},gArm);el("circle",{r:r,"class":"na-joint"},g);el("circle",{r:r*.55,"class":"na-cap"},g);return g;}
var jS=joint(4.4),jE=joint(4.1),j1=joint(3.2),j2=joint(3.1),j3=joint(3);
var gG=el("g",{},gArm);                               // Hand-E body and fingers, pointing left
el("rect",{x:-GR,y:-3.6,width:GR-2,height:7.2,rx:1.4,"class":"na-hand"},gG);
var fA=el("rect",{x:-3,width:6,height:1.8,rx:.7,"class":"na-finger"},gG);
var fB=el("rect",{x:-3,width:6,height:1.8,rx:.7,"class":"na-finger"},gG);

function link(r,ax,ay,bx,by){var dx=bx-ax,dy=by-ay,h=+r.getAttribute("height");
  r.setAttribute("x",0);r.setAttribute("y",-h/2);r.setAttribute("width",Math.hypot(dx,dy));
  r.setAttribute("transform","translate("+ax+","+ay+") rotate("+(Math.atan2(dy,dx)*180/Math.PI)+")");}
function at(g,x,y){g.setAttribute("transform","translate("+x+","+y+")");}

// state: base x, grasp point (gx, gy), gripper opening 0..1, marker x/width, lean while moving
var S={bx:0,gx:0,gy:0,open:0,mx:0,mw:0,lean:0};
var H=56,barY=50,K=1;      // bar height, the marker's top edge, and the arm's scale, read from the layout
var phase="idle",t0=0,raf=0,goal=null,from={},owner=null;
var reduce=window.matchMedia&&matchMedia("(prefers-reduced-motion: reduce)").matches;

function current(){return nav.querySelector("a[aria-current=page]")||nav.querySelector("a");}
var phone=window.matchMedia?matchMedia("(max-width:760px)"):{matches:false};
var brand=document.querySelector(".top .brand");
function measure(){var o=top.getBoundingClientRect(),n=nav.getBoundingClientRect();H=o.height;
  var r=current().getBoundingClientRect();barY=r.bottom-o.top-3;K=phone.matches?.8:1;
  // draw anywhere left of the chapter list's right end, except over the site name
  var R=Math.round(n.right-o.left),bx=0,by=0;
  if(brand){var rg=document.createRange();rg.selectNodeContents(brand);var t=rg.getBoundingClientRect();bx=Math.ceil(t.right-o.left+3);by=Math.ceil(t.bottom-o.top+2);}
  rig.style.clipPath="polygon("+bx+"px 0,"+R+"px 0,"+R+"px "+H+"px,0 "+H+"px,0 "+by+"px,"+bx+"px "+by+"px)";}
function linkBox(a){var r=a.getBoundingClientRect(),o=top.getBoundingClientRect(),cs=getComputedStyle(a),
  pl=parseFloat(cs.paddingLeft)||0,pr=parseFloat(cs.paddingRight)||0;return {x:r.left-o.left+pl,w:r.width-pl-pr};}

function hold(mx,mw){return {x:mx+2.5,y:barY+1.5};}            // the marker's left end, mid-thickness
function baseFor(gx){return gx-K*(GR+W23+OFF);}

function draw(){
  var ox=S.bx+S.lean*4*K;                                        // the base, in the bar
  gArm.setAttribute("transform","translate("+ox+","+H+") scale("+K+")");
  var bx=0,sy=-BASE,gx=(S.gx-ox)/K,gy=(S.gy-H)/K;                 // the arm's own frame
  var w3x=gx-GR,w2x=w3x-W23,w1x=w2x,w1y=gy+W12;
  // two-link IK from the shoulder to wrist 1, elbow up (as in the photo)
  var dx=w1x-bx,dy=w1y-sy,d=Math.max(Math.min(Math.hypot(dx,dy),L1+L2-.01),Math.abs(L1-L2)+.01);
  var a=Math.atan2(dy,dx),c=Math.acos((L1*L1+d*d-L2*L2)/(2*L1*d));
  var e1x=bx+L1*Math.cos(a+c),e1y=sy+L1*Math.sin(a+c),e2x=bx+L1*Math.cos(a-c),e2y=sy+L1*Math.sin(a-c);
  var ex=e1y<e2y?e1x:e2x,ey=e1y<e2y?e1y:e2y;
  at(gBase,0,0);
  link(lUp,bx,sy,ex,ey);link(lFo,ex,ey,w1x,w1y);link(lW1,w1x,w1y,w2x,gy);link(lW2,w2x,gy,w3x,gy);
  at(jS,bx,sy);at(jE,ex,ey);at(j1,w1x,w1y);at(j2,w2x,gy);at(j3,w3x,gy);
  var g=1.5+S.open*3;at(gG,gx,gy);fA.setAttribute("y",-g-1.8);fB.setAttribute("y",g);
  bar.style.transform="translate("+S.mx+"px,"+barY+"px)";bar.style.width=S.mw+"px";
}
function ease(u){return u<.5?2*u*u:1-Math.pow(-2*u+2,2)/2;}
function lerp(a,b,u){return a+(b-a)*u;}

var DUR={loosen:120,carry:620,grip:140};
function start(p){phase=p;t0=performance.now();from={bx:S.bx,gx:S.gx,gy:S.gy,open:S.open,mx:S.mx,mw:S.mw};if(!raf)raf=requestAnimationFrame(step);}
function step(now){
  raf=0;var u=Math.min((now-t0)/DUR[phase],1),k=ease(u),h;
  if(phase==="loosen"){S.open=lerp(from.open,.25,k);}
  else if(phase==="carry"){S.mx=lerp(from.mx,goal.x,k);S.mw=lerp(from.mw,goal.w,k);h=hold(S.mx,S.mw);
    S.gx=h.x;S.gy=h.y;S.bx=baseFor(h.x);S.lean=Math.sin(Math.PI*u)*(goal.x>from.mx?-1:1);}   // the base trails the move
  else if(phase==="grip"){S.open=lerp(from.open,0,k);S.lean=0;}
  draw();
  if(u<1){raf=requestAnimationFrame(step);return;}
  var next={loosen:"carry",carry:"grip"}[phase];
  if(next)start(next);else phase="idle";
}
function place(){measure();owner=current();var b=linkBox(owner);goal=b;S.mx=b.x;S.mw=b.w;
  var h=hold(b.x,b.w);S.gx=h.x;S.gy=h.y;S.bx=baseFor(h.x);S.open=0;S.lean=0;draw();}
function go(){var a=current();if(a===owner)return;owner=a;var b=linkBox(a);goal=b;
  if(reduce||!S.mw){place();return;}
  start("loosen");}

function reveal(){var a=current(),sl=nav.scrollLeft,r=a.getBoundingClientRect(),n=nav.getBoundingClientRect();
  if(nav.scrollWidth<=nav.clientWidth+1)return;
  nav.scrollLeft=sl+(r.left+r.width/2)-(n.left+n.width/2);       // centre it, at once
  var d=nav.scrollLeft-sl;if(d){S.mx-=d;S.gx-=d;S.bx-=d;draw();}}
document.addEventListener("pagechange",function(){requestAnimationFrame(function(){if(phase==="idle")reveal();go();});});
function keep(){if(phase==="idle"&&current()===owner)place();}
window.addEventListener("resize",keep);
nav.addEventListener("scroll",keep,{passive:true});
if(document.fonts&&document.fonts.ready)document.fonts.ready.then(keep);
reveal();place();
})();
