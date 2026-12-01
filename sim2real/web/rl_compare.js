"use strict";
function validateReport(v) {
  const fail = () => { throw Error("报告格式错误、非离线数据或回合数据不完整"); };
  const finite = Number.isFinite;
  if (!v || v.schema !== "car-nav-smoke-v0" || v.source !== "SIM_SMOKE" || v.real_motion !== false ||
      !Number.isSafeInteger(v.episodes_per_policy) || v.episodes_per_policy < 1 || v.episodes_per_policy > 10000 ||
      !Number.isSafeInteger(v.seed_start) || v.seed_start < 0 ||
      !Array.isArray(v.episodes) || v.episodes.length !== v.episodes_per_policy * 2 ||
      ![undefined, 1, 2].includes(v.report_version)) fail();
  const trace = v.report_version === 2;
  if (trace && (v.field_size_m !== 2.4 || v.dt_s !== 0.1)) fail();
  const groups = { traditional: new Map(), ppo: new Map() };
  const vec = (a,n) => Array.isArray(a) && a.length === n && a.every(finite);
  const xy = a => a[0]>=0 && a[0]<=2.4 && a[1]>=0 && a[1]<=2.4;
  for (const e of v.episodes) {
    if (!e || !["traditional","ppo"].includes(e.policy) || !Number.isSafeInteger(e.seed) ||
        e.seed < v.seed_start || e.seed >= v.seed_start+v.episodes_per_policy || groups[e.policy].has(e.seed) ||
        !Number.isInteger(e.steps) || e.steps<1 || e.steps>200 || !finite(e.reward) ||
        !["success","outside","timeout"].includes(e.outcome)) fail();
    if (trace && (!vec(e.goal,2) || !xy(e.goal) || !Array.isArray(e.trajectory) ||
        e.trajectory.length!==e.steps+1 || !e.trajectory.every(p=>vec(p,3)&&xy(p)))) fail();
    groups[e.policy].set(e.seed,e);
  }
  for (let i=0;i<v.episodes_per_policy;i++) {
    const seed=v.seed_start+i,a=groups.traditional.get(seed),b=groups.ppo.get(seed);
    if(!a||!b) fail();
    if(trace && (a.goal.some((x,j)=>Math.abs(x-b.goal[j])>1e-8) ||
       a.trajectory[0].some((x,j)=>Math.abs(x-b.trajectory[0][j])>1e-8))) fail();
  }
  return {groups,trace};
}
function summarize(rows) {
  const a=Array.from(rows), s=a.filter(r=>r.outcome==="success"), mean=(r,key)=>r.length?r.reduce((n,e)=>n+e[key],0)/r.length:null;
  return [100*s.length/a.length, s.length, a.filter(r=>r.outcome==="outside").length,
    a.filter(r=>r.outcome==="timeout").length,mean(a,"steps"),mean(s,"steps"),mean(a,"reward")];
}

const $=id=>document.getElementById(id);
const names=["传统控制","PPO"];
let report=null, data=null, timer=null, generation=0;
const metrics=["成功率 (%)","成功次数","越界次数","超时次数","平均步数","成功回合平均步数","平均累计奖励"];
const colors=["#63b3ff","#58e6c9"];
function pause(){clearInterval(timer);timer=null;$("play").textContent="播放";}
function clear(){pause();report=data=null;$("summary").replaceChildren();$("seed").replaceChildren();$("meta").textContent="";$("frame").textContent="";$("progress").value=0;for(const id of ["seed","progress","play"])$(id).disabled=true;for(const id of ["traditional","ppo"]) {const c=$(id);c.getContext("2d").clearRect(0,0,c.width,c.height);} }
function draw(canvas,episode,color,step){
 const ctx=canvas.getContext("2d"), w=canvas.width,h=canvas.height,m=28,k=(w-2*m)/2.4;
 ctx.clearRect(0,0,w,h);ctx.fillStyle="#0a1726";ctx.fillRect(0,0,w,h);
 ctx.strokeStyle="#294057";ctx.lineWidth=1;
 const X=x=>m+x*k,Y=y=>h-m-y*k;
 for(let i=0;i<=4;i++){let a=i*.6;ctx.beginPath();ctx.moveTo(X(a),Y(0));ctx.lineTo(X(a),Y(2.4));ctx.moveTo(X(0),Y(a));ctx.lineTo(X(2.4),Y(a));ctx.stroke();}
 ctx.fillStyle="#9eb1c3";ctx.font="12px system-ui";ctx.fillText("0",8,h-10);ctx.fillText("2.4 m",w-48,h-10);
 if(!episode||!data.trace){ctx.fillText("旧报告没有轨迹数据，请重新 compare",m,h/2);return;}
 const goal=episode.goal,trace=episode.trajectory,j=Math.min(step,trace.length-1);
 ctx.strokeStyle="#f4bc68";ctx.lineWidth=2;ctx.beginPath();ctx.arc(X(goal[0]),Y(goal[1]),.05*k,0,Math.PI*2);ctx.stroke();
 ctx.strokeStyle=color;ctx.lineWidth=3;ctx.beginPath();for(let i=0;i<=j;i++){const p=trace[i];if(i===0)ctx.moveTo(X(p[0]),Y(p[1]));else ctx.lineTo(X(p[0]),Y(p[1]));}ctx.stroke();
 const p=trace[j];ctx.save();ctx.translate(X(p[0]),Y(p[1]));ctx.rotate(-p[2]);ctx.fillStyle=color;ctx.beginPath();ctx.moveTo(9,0);ctx.lineTo(-7,-6);ctx.lineTo(-7,6);ctx.closePath();ctx.fill();ctx.restore();
 ctx.fillStyle="#c9d9e9";ctx.fillText("步 "+j+" / "+episode.steps+" · "+(j===episode.steps?episode.outcome:"running"),m,18);
}
function pair(){const seed=Number($("seed").value);return [data.groups.traditional.get(seed),data.groups.ppo.get(seed)];}
function render(){if(!data)return;const [a,b]=pair(),step=Number($("progress").value);draw($("traditional"),a,colors[0],step);draw($("ppo"),b,colors[1],step);$("frame").textContent=data.trace?"仿真时间 "+(step*report.dt_s).toFixed(1)+" s · "+a.outcome+" / "+b.outcome:"旧版报告：仅显示统计；重新运行 compare 生成轨迹。";}
function select(){pause();const [a,b]=pair();$("progress").max=Math.max(a.steps,b.steps);$("progress").value=0;render();}
function load(v){
 data=validateReport(v);report=v;
 const cols=[summarize(data.groups.traditional.values()),summarize(data.groups.ppo.values())];
 for(let i=0;i<metrics.length;i++){const tr=document.createElement("tr");for(const s of [metrics[i],...cols.map(c=>c[i]===null?"—":Number(c[i].toFixed(2)).toString())]){const td=document.createElement("td");td.textContent=s;tr.append(td);}$("summary").append(tr);}
 for(let i=0;i<v.episodes_per_policy;i++){const seed=v.seed_start+i,o=document.createElement("option");o.value=seed;o.textContent=seed;$("seed").append(o);}
 $("meta").textContent=v.episodes_per_policy+" 回合/组 · seed "+v.seed_start+" · 模型 SHA256 "+(typeof v.model_sha256==="string"?v.model_sha256:"未记录");
 $("seed").disabled=false;$("progress").disabled=$("play").disabled=!data.trace;select();
}
$("report").addEventListener("change",async e=>{const token=++generation;clear();$("catalog").value="";const f=e.target.files[0];if(!f){$("status").textContent="等待选择报告";return;}try{if(f.size>64*1024*1024)throw Error("文件超过 64 MiB");const v=JSON.parse(await f.text());if(token!==generation)return;load(v);$("status").textContent="已读取 "+f.name+" · SIM_SMOKE / 仅离线";}catch(err){if(token!==generation)return;clear();$("status").textContent=err.message;}});
$("seed").addEventListener("change",select);$("progress").addEventListener("input",()=>{pause();render();});
$("play").addEventListener("click",()=>{if(!data?.trace)return;if(timer!==null){pause();return;}if(Number($("progress").value)>=Number($("progress").max))$("progress").value=0;render();$("play").textContent="暂停";timer=setInterval(()=>{const p=$("progress");p.value=Number(p.value)+1;render();if(Number(p.value)>=Number(p.max))pause();},100);});
async function readCatalogReport(id){
 const token=++generation;clear();
 if(!id){$("status").textContent="请选择对比实验";return;}
 $("status").textContent="正在加载 "+id;
 try{
  const response=await fetch("/api/rl/report?id="+encodeURIComponent(id),{cache:"no-store"});
  if(!response.ok)throw Error("读取报告失败（HTTP "+response.status+"）");
  const v=await response.json();if(token!==generation)return;
  load(v);$("status").textContent="已读取 "+id+" · SIM_SMOKE / 仅离线";
 }catch(err){if(token===generation){clear();$("status").textContent=err.message;}}
}
async function refreshCatalog(){
 const token=++generation;clear();const el=$("catalog");el.disabled=true;el.replaceChildren();
 const prompt=document.createElement("option");prompt.value="";prompt.textContent="请选择实验";el.append(prompt);
 if(location.protocol==="file:"){
  $("status").textContent="当前是静态文件。请启动 RL Sim2Real 服务，通过 http://127.0.0.1:8081/rl_compare.html 打开，或展开手动导入。";return;
 }
 $("status").textContent="正在扫描本地实验目录…";
 try{
  const response=await fetch("/api/rl/reports",{cache:"no-store"});
  if(!response.ok)throw Error("实验列表不可用（HTTP "+response.status+"）");
  const v=await response.json();if(token!==generation)return;
  if(!Array.isArray(v.reports))throw Error("实验列表格式错误");
  for(const r of v.reports){
   if(typeof r.id!=="string"||typeof r.label!=="string")continue;
   const option=document.createElement("option");option.value=r.id;option.textContent=r.label;el.append(option);
  }
  if(el.options.length===1){$("status").textContent="未找到 compare*.json。请先运行 compare 生成报告，再刷新列表。";return;}
  el.disabled=false;el.selectedIndex=1;await readCatalogReport(el.value);
 }catch(err){if(token===generation)$("status").textContent=err.message+"；请确认启动的是最新 RL 分支服务，或手动导入。";}
}
$("catalog").addEventListener("change",()=>readCatalogReport($("catalog").value));
$("refresh").addEventListener("click",refreshCatalog);
clear();
refreshCatalog();
