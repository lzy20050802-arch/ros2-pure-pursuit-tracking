"use strict";
const $ = id => document.getElementById(id);
const colors = ["#355dbb","#0a897a","#ca552a"];
const names = ["固定 "+RUNS.length+" m","速度","速度 + 曲率"];
const fmt = n => n.toFixed(2);
let group, trial, time = 0, end, playing = false, last, ref;
$("key").innerHTML=names.map((n,i)=>'<span style="--color:'+colors[i]+'">'+n+'</span>').join("");

function curve(shape,offset){
  const a=Math.atan(Math.PI*.2);
  return Array.from({length:801},(_,i)=>{
    let t=i/800,x=8*t,y=.8*Math.sin(2*Math.PI*t);
    if(shape==="line")return [x,-offset];
    if(shape==="arc")return [2*Math.sin(Math.PI*t),2*(1-Math.cos(Math.PI*t))-offset];
    return [x*Math.cos(a)+y*Math.sin(a), y*Math.cos(a)-x*Math.sin(a)-offset];
  });
}

function canvas(id) {
  let c=$(id),w=c.clientWidth,h=c.clientHeight,d=devicePixelRatio;
  if(c.width!==Math.round(w*d)||c.height!==Math.round(h*d)){
    c.width=Math.round(w*d); c.height=Math.round(h*d);
  }
  const ctx=c.getContext("2d");
  ctx.setTransform(d,0,0,d,0,0);
  ctx.clearRect(0,0,w,h);
  return [ctx,w,h];
}

function line(ctx,points,color,width=1,dash=[]){
  ctx.beginPath();
  points.forEach(([x,y],i)=>i?ctx.lineTo(x,y):ctx.moveTo(x,y));
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([]);
}

function dot(c,x,y,color,r=4){
  c.beginPath();c.arc(x,y,r,0,2*Math.PI);c.fillStyle=color;c.fill();
}

function map(frame,index){
  const [c,w,h]=canvas("map"),xs=ref.map(p=>p[0]),ys=ref.map(p=>p[1]);
  const x0=Math.min(...xs),x1=Math.max(...xs),y0=Math.min(...ys),y1=Math.max(0,...ys);
  const k=Math.min((w-64)/(x1-x0+.3),(h-60)/(y1-y0+.3));
  const X=x=>w/2+(x-(x0+x1)/2)*k,Y=y=>h/2-(y-(y0+y1)/2)*k;
  for(let i=-14;i<=16;i++){
    line(c,[[X(i),0],[X(i),h]],"#203b4e");
    line(c,[[0,Y(i)],[w,Y(i)]],"#203b4e");
  }
  line(c,ref.map(([x,y])=>[X(x),Y(y)]),"#b7c6d3",2,[6,5]);
  const path=trial[5].slice(0,index+1).map(r=>[X(r[1]),Y(r[2])]);
  line(c,path,"#41e1bf",3);
  const goal=ref.at(-1);
  dot(c,X(goal[0]),Y(goal[1]),"#e3ebf6",6);
  dot(c,X(goal[0]),Y(goal[1]),"#102537",3);
  let [,x,y,yaw,ox,oy,,,L,gx,gy]=frame;
  if(L>0){
    line(c,[[X(ox),Y(oy)],[X(gx),Y(gy)]],"#ffb54f",2,[3,2]);
    c.beginPath();c.arc(X(ox),Y(oy),k*L,0,Math.PI*2);
    c.strokeStyle="#ffb54f80";c.lineWidth=1;c.stroke();
  }
  c.save();c.translate(X(x),Y(y));c.rotate(-yaw);
  const a=Math.max(18,k*.40);
  c.fillStyle="#060f19";for(let dir of [-1,1])c.fillRect(-a*.2,dir*a*.4-a*.065,a*.4,a*.13);
  c.fillStyle="#41e1bf";c.fillRect(-a/2,-a*.325,a,a*.65);
  c.fillStyle="#163c48";c.fillRect(.27*a,-.26*a,.12*a,.52*a);c.restore();
  dot(c,X(ox),Y(oy),"#bdb0ff",3);
  if(L>0)dot(c,X(gx),Y(gy),"#ffbe57",4.5);
  c.fillStyle="#c7d6e4";c.font="12px Segoe UI";
  line(c,[[16,h-16],[16+k,h-16]],"#c7d6e4",2);
  c.fillText("1 m",16+k+6,h-12);
}

function chart(){
  const [c,w,h]=canvas("chart"),mode=$("zoom").value;
  let maxTime=Math.max(...group.map(g=>g[5].at(-1)[0]));
  let t0=mode==="end"?maxTime-3:0, t1=mode==="start"?3:maxTime;
  let lines=group.map(g=>g[5].filter(r=>r[0]>=t0&&r[0]<=t1));
  let peak=Math.max(1,...lines.flat().map(r=>r[11]*1000));
  peak=Math.ceil(peak/4)*4;
  const X=t=>36+(w-60)*(t-t0)/(t1-t0),Y=e=>h-25-e*(h-41)/peak;
  c.font="11px Segoe UI";c.fillStyle="#52667e";
  for(let i=0;i<=4;i++){
    const y=Y(peak*i/4);
    line(c,[[36,y],[w-20,y]],"#dce4ed");
    c.textAlign="right";c.fillText(peak*i/4,29,y+4);
    const t=t0+(t1-t0)*i/4;
    c.textAlign="center";c.fillText(t.toFixed(1)+"s",X(t),h-5);
  }
  lines.forEach((rows,i)=>line(c,rows.map(r=>[X(r[0]),Y(r[11]*1000)]),colors[i],group[i]===trial?2.6:1.4));
  if(time>=t0&&time<=t1){
    line(c,[[X(time),10],[X(time),h-25]],"#52667e",1,[4,3]);
    group.forEach((g,i)=>{
      const r=g[5][Math.round(10*time)];
      if(r&&r[11]*1000<=peak)dot(c,X(time),Y(r[11]*1000),colors[i],3);
    });
  }
}

function render(){
  const index = time >= end ? trial[5].length-1 : Math.min(trial[5].length-1,Math.round(time*10));
  const r=trial[5][index];
  $("time").textContent=fmt(time)+" / "+fmt(end)+" s";$("seek").value=time;
  $("metrics").innerHTML=["线速度 m/s","角速度 rad/s","前视距离 m","横向误差 mm","里程计漂移 mm"]
    .map((n,i)=>"<div><small>"+n+"</small><b>"+fmt([r[6],r[7],r[8],r[11]*1000,r[12]*1000][i])+"</b></div>").join("");
  map(r,index);chart();
}
function choose(reset=true){
  let shape=$("shape").value,offset=+$("offset").value;
  group=RUNS.cases.filter(g=>g[0]===shape&&String(g[1])===$("speed").value&&g[2]===offset);
  trial=group.find(g=>g[3]===$("method").value);
  ref=curve(shape,offset);
  end=trial[5].at(-1)[0];time=reset?0:Math.min(end,time);
  $("seek").max=end;
  $("run").textContent="TEST / "+String(1+RUNS.cases.indexOf(trial)).padStart(3,"0")+" · 网格 1 m";
  $("results").innerHTML=group.map((g,i)=>{
    let [rm,peak,t,final,tv,ok]=g[4];
    return '<tr class="'+(g===trial?"sel":"")+'"><td><button style="--color:'+colors[i]+'">'+names[i]+'</button></td>'+
      [rm*1000,peak*1000,t,final*1000,tv].map((v,j)=>'<td class="'+(!ok&&j===3?'fail':'')+'">'+fmt(v)+'</td>').join("")+'</tr>';
  }).join("");
  Array.from($("results").rows).forEach((tr,i)=>tr.onclick=()=>{
    $("method").value=group[i][3];choose(false);setPlaying(false);
  });
  const best=group.reduce((a,b)=>a[4][0]<=b[4][0]?a:b);
  $("note").textContent=group.some(g=>!g[4][5])?
    "速度 + 曲率策略触发了里程计停车条件，但车体真值未进入 50 mm 容差。拖到末帧，比较里程计漂移与终点误差。":
    "三种策略均通过终点验收。"+names[group.indexOf(best)]+" 的横向 RMSE 最小。最大偏差包含初始偏移，切到末段可观察收敛后的误差。";
  render();
}
function setPlaying(active){
  playing=active;last=performance.now();$("play").textContent=active?"暂停":time>=end?"重播":"播放";
}
function step(now){
  if(playing){
    time=Math.min(end,time+Math.max(0,now-last)*Number($("rate").value)/1000);
    last=now;render();if(time>=end)setPlaying(false);
  }
  requestAnimationFrame(step);
}
$("bad").onclick=()=>{
  $("shape").value="arc";$("speed").value="0.5";$("offset").value="0.2";$("method").value="combined";
  $("zoom").value="end";choose();time=end;setPlaying(false);render();
};
$("play").onclick=()=>{if(time>=end)time=0;setPlaying(!playing)};
$("seek").oninput=()=>{time=+$("seek").value;setPlaying(false);render()};
for(const id of ["speed","offset","shape","method"])$(id).onchange=()=>{if(id!=="method")$("zoom").value="full";choose(id!=="method");setPlaying(false)};
$("zoom").onchange=render;
window.onresize=render;
choose();time=6.5;render();requestAnimationFrame(step);
