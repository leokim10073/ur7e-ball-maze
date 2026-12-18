/* The control loop as six blocks, fixed in the corner of every page. The block (or blocks) of the chapter
   you are reading is filled yellow; on the home page it follows the step you have scrolled to. Clicking a
   block opens its chapter. "Show rates" enlarges it and adds the rates and delays on the wires. */
(function(){
var NS="http://www.w3.org/2000/svg";
var root=document.getElementById("loopmap"),svg=document.getElementById("lm-svg"),btn=document.getElementById("lm-btn");
if(!root||!svg)return;
var W=84,H=40;
var BLOCKS={
  camera:{x:8,y:18,label:"Camera",chap:"see"},
  perception:{x:123,y:18,label:"Perception",chap:"see"},
  planner:{x:238,y:18,label:"Planner",chap:"plan"},
  controller:{x:238,y:110,label:"Controller",chap:"steer"},
  tilt:{x:123,y:110,label:"tilt_control",chap:"tilt"},
  arm:{x:8,y:110,label:"UR7e",chap:"tilt"}
};
var BY_CHAPTER={home:["camera"],setup:["camera","arm"],see:["camera","perception"],plan:["planner"],
  tilt:["tilt","arm"],steer:["controller"],together:Object.keys(BLOCKS),results:[],learned:[]};
function el(n,a,p){var e=document.createElementNS(NS,n);for(var k in a)e.setAttribute(k,a[k]);if(p)p.appendChild(e);return e;}
function txt(cls,x,y,s,p){var t=el("text",{"class":cls,x:x,y:y},p);t.textContent=s;return t;}
svg.setAttribute("viewBox","0 0 330 170");
var defs=el("defs",{},svg),mk=el("marker",{id:"lm-ah",viewBox:"0 0 10 10",refX:9,refY:5,markerWidth:6,markerHeight:6,orient:"auto"},defs);
el("path",{d:"M0,0L10,5L0,10z",fill:"#10233F"},mk);
function wire(d){el("path",{"class":"wire",d:d,"marker-end":"url(#lm-ah)"},svg);}
var b=BLOCKS,cy1=b.camera.y+H/2,cy2=b.arm.y+H/2;
wire("M"+(b.camera.x+W)+","+cy1+"H"+(b.perception.x-1));
wire("M"+(b.perception.x+W)+","+cy1+"H"+(b.planner.x-1));
wire("M"+(b.planner.x+W/2)+","+(b.planner.y+H)+"V"+(b.controller.y-1));
wire("M"+(b.controller.x)+","+cy2+"H"+(b.tilt.x+W+1));
wire("M"+(b.tilt.x)+","+cy2+"H"+(b.arm.x+W+1));
wire("M"+(b.arm.x+W/2)+","+(b.arm.y)+"V"+(b.camera.y+H+1));
// what travels on each wire, and how often (shown when enlarged)
txt("sig",115,12,"image",svg);txt("rate",115,72,"60 fps",svg);
txt("sig",230,12,"ball state",svg);txt("rate",230,72,"59 Hz",svg);
txt("sig",300,90,"route",svg);
txt("sig",230,104,"tilt command",svg);txt("rate",230,164,"60 Hz",svg);
txt("sig",115,104,"joint velocities",svg);txt("rate",115,164,"500 Hz",svg);
txt("sig",30,90,"ball rolls",svg);
txt("rate",165,90,"camera to board motion ≈ 60 ms",svg);
var nodes={};
Object.keys(BLOCKS).forEach(function(k){var B=BLOCKS[k];
  var g=el("g",{"class":"blk",tabindex:0,role:"link","aria-label":B.label+": open its chapter"},svg);
  el("rect",{x:B.x,y:B.y,width:W,height:H},g);txt("",B.x+W/2,B.y+H/2+1,B.label,g);
  function go(){location.hash="#"+B.chap;}
  g.addEventListener("click",go);g.addEventListener("keydown",function(e){if(e.key==="Enter"||e.key===" "){e.preventDefault();go();}});
  nodes[k]=g;});
function highlight(list){Object.keys(nodes).forEach(function(k){nodes[k].classList.toggle("on",list.indexOf(k)>=0);});}
btn.addEventListener("click",function(){var big=!root.classList.contains("big");root.classList.toggle("big",big);
  btn.setAttribute("aria-expanded",big?"true":"false");btn.querySelector("span").textContent=big?"hide rates":"show rates";});
document.addEventListener("pagechange",function(e){highlight(BY_CHAPTER[e.detail]||[]);});
document.addEventListener("loop:block",function(e){if(window.SITE&&window.SITE.current()==="home")highlight([e.detail]);});
if(window.SITE)highlight(BY_CHAPTER[window.SITE.current()]||[]);
window.LOOPMAP={highlight:highlight};
})();
