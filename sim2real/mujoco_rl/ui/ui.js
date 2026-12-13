"use strict";
const $=id=>document.getElementById(id);
let token="", busy=false, pending=false;
const fmt=(v,n=1)=>Number.isFinite(v)?v.toFixed(n):"—";
const pct=v=>Number.isFinite(v)?fmt(v*100)+"%":"—";
for(const b of document.querySelectorAll("nav button")) b.onclick=()=>{
  document.querySelectorAll("nav button").forEach(n=>n.classList.toggle("active",n===b));
  document.querySelectorAll(".page").forEach(n=>n.hidden=n.id!==b.dataset.page);
  $("crumb").textContent=b.textContent;
};
function graph(id, values, color, bounds){
  const c=$(id),x=c.getContext("2d"),w=c.width,h=c.height;
  x.clearRect(0,0,w,h);x.font="13px sans-serif";
  if(!values.length){x.fillStyle="#a1a1aa";x.fillText("暂无真实训练数据",20,30);return;}
  const lo=bounds?bounds[0]:Math.min(...values)-.1,hi=bounds?bounds[1]:Math.max(...values)+.1;
  const pos=(v,i)=>[45+i*(w-65)/Math.max(1,values.length-1),15+(hi-v)*(h-45)/(hi-lo)];
  for(let i=0;i<=4;i++){const yy=15+i*(h-45)/4;x.strokeStyle="#27272a";x.beginPath();x.moveTo(45,yy);x.lineTo(w-15,yy);x.stroke();x.fillStyle="#a1a1aa";x.fillText(fmt(hi-(hi-lo)*i/4,1),3,yy+5);}
  x.strokeStyle=color;x.lineWidth=2;x.beginPath();values.forEach((v,i)=>{const [a,b]=pos(v,i);if(i===0)x.moveTo(a,b);else x.lineTo(a,b);});x.stroke();
  if(values.length===1){const [a,b]=pos(values[0],0);x.fillStyle=color;x.fillRect(a-2,b-2,4,4);}
  x.fillStyle="#a1a1aa";x.fillText("最近 "+values.length+" 回合",45,h-5);
}
function scene(p){
  const c=$("scene"),x=c.getContext("2d"),w=c.width,h=c.height,s=(h-40)/2.4,ox=(w-2.4*s)/2,oy=h-20;
  x.clearRect(0,0,w,h);x.strokeStyle="#3f3f46";
  for(let i=0;i<=12;i++){x.beginPath();x.moveTo(ox+i*.2*s,20);x.lineTo(ox+i*.2*s,oy);x.stroke();x.beginPath();x.moveTo(ox,oy-i*.2*s);x.lineTo(ox+2.4*s,oy-i*.2*s);x.stroke();}
  if(!p){$("pose").textContent="等待实际 MuJoCo 状态";return;}
  const px=v=>ox+v[0]*s,py=v=>oy-v[1]*s;
  x.save();x.translate(px(p.base),py(p.base));x.rotate(-p.yaw);
  x.fillStyle="#818cf8";x.fillRect(-.12*s,-.09*s,.24*s,.18*s);
  x.fillStyle="#71717a";for(const a of [-.093,.093])for(const b of [-.11,.11])x.fillRect((a-.04)*s,(b-.015)*s,.08*s,.03*s);
  x.strokeStyle="#fbbf24";x.lineWidth=3;const jaw=.055-p.jaw;
  for(const j of [-jaw,jaw]){x.beginPath();x.moveTo(.145*s,j*s);x.lineTo(.235*s,j*s);x.stroke();}x.restore();
  x.fillStyle=p.latched?"#34d399":"#f87171";x.fillRect(px(p.cube)-.025*s,py(p.cube)-.025*s,.05*s,.05*s);
  $("pose").textContent="物料高度 "+fmt(p.cube[2]*1000,0)+" mm · "+(p.latched?"虚拟抓取已连接":"未抓取");
}
function controls(){
  for(const id of ["start","check","preview","evaluate","play","budget","seed","episodes","policy"]) $(id).disabled=busy||pending;
  for(const b of document.querySelectorAll(".stop"))b.disabled=!busy||pending;
  if(!$("policy").value){$("evaluate").disabled=true;$("play").disabled=true;}
}
function render(s){
  busy=["RUNNING","STOPPING"].includes(s.state);
  $("state").textContent=s.state+(s.mode?" / "+s.mode.toUpperCase():"");
  const t=s.telemetry;
  $("steps").textContent=t?t.steps.toLocaleString()+" / "+t.budget.toLocaleString():"—";
  $("progress").style.width=t?Math.min(100,t.steps/t.budget*100)+"%":"0%";
  $("success").textContent=pct(t?.success_rate);$("samples").textContent=t?t.sample_count+" 回合样本":"暂无样本";
  $("reward").textContent=fmt(t?.mean_return,2);$("fps").textContent=fmt(t?.fps,0);scene(t?.pose);
  const rows=t?.history||[];
  graph("rewardChart",rows.map(r=>r.r),"#818cf8");
  graph("successChart",rows.map((r,i)=>{const a=rows.slice(Math.max(0,i-19),i+1);return a.filter(z=>z.success).length/a.length;}),"#34d399",[0,1]);
  const prev=$("policy").value, choices=s.runs.filter(r=>r.policy);
  const select=$("policy");
  if(Array.from(select.options).map(o=>o.value).join()!==choices.map(r=>r.id).join()){
    select.replaceChildren(...choices.map(r=>new Option(r.id,r.id)));
    if(choices.some(r=>r.id===prev))select.value=prev;
  }
  $("runRows").replaceChildren(...s.runs.map(r=>{const tr=document.createElement("tr");for(const v of [r.id,r.config.mode,r.config.seed,r.config.steps,r.policy?"policy.zip":"—"]){const td=document.createElement("td");td.textContent=v;tr.append(td);}return tr;}));
  const e=s.evaluation||s.runs.find(r=>r.evaluation)?.evaluation;
  $("evalResult").textContent=e?"回合 "+e.completed+"/"+e.requested+"\n成功率 "+pct(e.success_rate)+"\n平均回报 "+fmt(e.mean_return,2):"尚无评估结果";
  $("log").textContent=s.log||"暂无日志";controls();
}
async function poll(){
  try{const res=await fetch("/api/status",{cache:"no-store"});if(!res.ok)throw Error("HTTP "+res.status);render(await res.json());}
  catch(e){$("state").textContent="OFFLINE";busy=true;controls();}
  finally{setTimeout(poll,750);}
}
async function command(path,data){
  if(pending)return;pending=true;controls();
  try{const r=await fetch(path,{method:"POST",headers:{"Content-Type":"application/json","X-Car-Token":token},body:JSON.stringify(data)});const j=await r.json();if(!r.ok)throw Error(j.error||r.status);$("message").textContent="请求已接收";if(path==="/api/start")busy=true;}
  catch(e){$("message").textContent=e.message;alert(e.message);}
  finally{pending=false;controls();}
}
const config=mode=>({mode,steps:Number($("budget").value),seed:mode==="evaluate"?1000:Number($("seed").value),episodes:Number($("episodes").value)});
$("start").onclick=()=>command("/api/start",config("train"));
$("check").onclick=()=>command("/api/start",config("check"));
$("preview").onclick=()=>command("/api/start",config("view"));
$("evaluate").onclick=()=>command("/api/start",{...config("evaluate"),policy:$("policy").value});
$("play").onclick=()=>command("/api/start",{...config("view"),policy:$("policy").value});
for(const b of document.querySelectorAll(".stop"))b.onclick=()=>command("/api/stop",{});
(async()=>{try{token=(await (await fetch("/api/session")).json()).token;await poll();}catch(e){$("state").textContent="OFFLINE";busy=true;controls();}})();
