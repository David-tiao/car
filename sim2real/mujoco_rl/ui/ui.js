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
const view=new CarScene3D.View($("scene"));
let fieldZones=null;
function drawField(z){
 const c=$("fieldMap"),x=c.getContext("2d"),s=240,ox=52,oy=642;
 const px=v=>ox+v*s,py=v=>oy-v*s;
 x.clearRect(0,0,c.width,c.height);x.fillStyle="#101014";x.fillRect(0,0,c.width,c.height);
 function rect(r,color){x.fillStyle=color;x.fillRect(px(r[0]),py(r[3]),(r[2]-r[0])*s,(r[3]-r[1])*s);x.strokeStyle="#3f3f46";x.lineWidth=1;x.strokeRect(px(r[0]),py(r[3]),(r[2]-r[0])*s,(r[3]-r[1])*s);}
 function label(t,a,b,color="#18181b",size=15){x.font=size+"px sans-serif";x.textAlign="center";x.textBaseline="middle";x.fillStyle=color;x.fillText(t,px(a),py(b));}
 function circle(a,b,r,color,stroke=false){x.beginPath();x.arc(px(a),py(b),s*r,0,Math.PI*2);if(stroke){x.strokeStyle=color;x.lineWidth=4;x.stroke();}else{x.fillStyle=color;x.fill();}}
 rect([0,0,...z.field_size],"#a1a1aa");
 z.yellow.forEach(r=>rect(r,"#f1e66b"));z.blue.forEach((r,i)=>{rect(r,"#315cda");label("启停区"+(i+1),(r[0]+r[2])/2,(r[1]+r[3])/2,"#fff",13);});
 z.work.forEach(r=>rect(r,"#fafafa"));
 circle(...z.raw_disk.center,z.raw_disk.radius,"#fff1cb");
 for(const [a,b,color] of [...z.storage_rings,...z.process_rings])circle(a,b,.03,color,true);
 label("原料区",1.2,2.17);label("暂存区",.31,1.2);label("粗加工区",1.2,.25);label("田字形禁行区",1.2,1.2);label("2.4 m",1.2,-.13,"#d4d4d8");
 x.save();x.translate(19,py(1.2));x.rotate(-Math.PI/2);x.fillStyle="#d4d4d8";x.font="15px sans-serif";x.textAlign="center";x.fillText("2.4 m",0,0);x.restore();
}
(async()=>{try{const r=await fetch("/api/field",{cache:"no-store"});if(!r.ok)throw Error("map");const z=await r.json();if(z.field_size?.join()!=="2.4,2.4"||z.yellow?.length!==4||z.blue?.length!==2||z.work?.length!==2)throw Error("map schema");drawField(z);fieldZones=z;$("fieldOverview").disabled=false;$("fieldStatus").textContent="坐标来源：competition_v1/zones.json";}catch(e){$("fieldStatus").textContent="项目地图读取失败；未使用替代坐标";}})();
$("fieldOverview").onclick=()=>{if(fieldZones){view.fieldOverview(fieldZones);$("follow").textContent="跟随小车：关";}};
let liveFrame=null,replay=null,replayRun=null,liveRun=null,playTimer=null,replaying=false;
function showFrame(p){
  view.set(p);
  $("follow").textContent="跟随小车："+(view.follow?"开":"关");
  const active=p?(p.latched?"phaseLift":Math.max(...p.jaws)>.006?"phaseGrip":"phaseApproach"):null;
  for(const id of ["phaseApproach","phaseGrip","phaseLift"])$(id).classList.toggle("current",id===active);
  $("pose").textContent=p?("物料 "+fmt(p.cube[2]*1000,1)+" mm · 左/右夹爪 "+p.jaws.map(v=>fmt(v*1000,1)).join(" / ")+" mm · "+(p.success?"提升成功":p.latched?"虚拟抓取已连接":"未抓取")+" · "+p.source):"等待实际 MuJoCo 状态";
}
$("focus").onclick=()=>view.focus();
$("cameraReset").onclick=()=>view.reset();
$("follow").onclick=()=>{view.follow=!view.follow;if(view.follow)view.field=null;showFrame(view.frame);};
function pauseReplay(){clearTimeout(playTimer);playTimer=null;$("replayPlay").textContent="播放";}
function seek(i){if(!replay)return;const n=Math.max(0,Math.min(replay.frames.length-1,i));$("timeline").value=n;showFrame(replay.frames[n]);$("replayTime").textContent=fmt(replay.frames[n].time,2)+" s / "+fmt(replay.frames.at(-1).time,2)+" s · "+(replay.success?"任务成功":"任务未成功");}
function tickReplay(){const n=Number($("timeline").value);if(n>=replay.frames.length-1){pauseReplay();return;}seek(n+1);playTimer=setTimeout(tickReplay,1000*replay.dt/Number($("replaySpeed").value));}
$("timeline").oninput=()=>{pauseReplay();seek(Number($("timeline").value));};
$("replayPlay").onclick=()=>{if(!replay)return;if(playTimer){pauseReplay();return;}if(Number($("timeline").value)>=replay.frames.length-1)seek(0);$("replayPlay").textContent="暂停";tickReplay();};
function returnLive(){pauseReplay();replaying=false;replay=null;replayRun=null;$("timeline").disabled=true;$("replayPlay").disabled=true;$("replayTime").textContent="实时模式";showFrame(liveFrame);}
$("live").onclick=returnLive;
$("replayLoad").onclick=async()=>{try{
  const res=await fetch("/api/replay",{cache:"no-store"});if(!res.ok)throw Error("回放读取失败");
  const j=await res.json();if(!j.data?.frames?.length)throw Error("请先等待一次抓取演示结束");
  pauseReplay();replay=j.data;replayRun=j.run;replaying=true;$("timeline").max=replay.frames.length-1;$("timeline").disabled=false;$("replayPlay").disabled=false;seek(0);
}catch(e){alert(e.message);}};
async function pollScene(){try{
  const res=await fetch("/api/scene",{cache:"no-store"});if(!res.ok)throw Error("scene offline");
  const j=await res.json();if(j.run!==liveRun){liveRun=j.run;if(replaying&&replayRun!==j.run)returnLive();}
  liveFrame=j.data;if(!replaying)showFrame(liveFrame);
}catch(e){liveFrame=null;if(!replaying)showFrame(null);}
finally{setTimeout(pollScene,100);}}
pollScene();
const obsNames=["target_dx (m)","target_dy (m)","target_dz (m)","base_vx (m/s)","base_vy (m/s)","yaw_rate (rad/s)","sin_yaw","cos_yaw","lift (m)","lift_velocity (m/s)","jaw_left (m)","jaw_right (m)","jaw_left_velocity (m/s)","jaw_right_velocity (m/s)","virtual_latch (0/1)","cube_vx_world (m/s)","cube_vy_world (m/s)","cube_vz_world (m/s)","cube_height_world (m)"];
const obsDefaults=[.2,0,-.005,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,.025];
const obsInputs=obsNames.map((name,i)=>{const label=document.createElement("label"),input=document.createElement("input");label.textContent=i+" · "+name;input.type="number";input.step="any";input.value=obsDefaults[i];label.append(input);$("obsFields").append(label);return input;});
let inspected=null,modelSeen=null;
function heatmap(){
 const layer=inspected?.parameters[Number($("weightLayer").value)],c=$("weightMap"),x=c.getContext("2d");
 x.clearRect(0,0,c.width,c.height);if(!layer)return;
 const vals=layer.shape.length===2?layer.values:[layer.values],nr=vals.length,nc=vals[0].length,abs=Math.max(Math.abs(layer.min),Math.abs(layer.max),1e-12);
 for(let r=0;r<nr;r++)for(let k=0;k<nc;k++){const v=vals[r][k]/abs,t=Math.abs(v);x.fillStyle=v>=0?"rgb("+Math.round(240-180*t)+","+Math.round(240-110*t)+",245)":"rgb(245,"+Math.round(240-180*t)+","+Math.round(240-180*t)+")";x.fillRect(k*c.width/nc,r*c.height/nr,c.width/nc+.2,c.height/nr+.2);}
 $("weightStats").textContent=layer.name+" · "+layer.shape.join(" × ")+" · n="+layer.count+" · mean "+fmt(layer.mean,5)+" · std "+fmt(layer.std,5)+" · scale ±"+fmt(abs,5);
}
$("weightLayer").onchange=heatmap;
function clearModel(){
 inspected=null;modelSeen=null;$("weightLayer").replaceChildren();heatmap();
 for(const id of ["paramTotal","paramActor","paramCritic"])$(id).textContent="—";
 $("weightStats").textContent="暂无权重数据";$("architecture").textContent="";$("inference").textContent="暂无推理结果";$("exportReport").textContent="尚未导出";
}
$("modelPolicy").onchange=clearModel;
function showModel(r){
 const m=r.data;if(!m||m.policy_run!==$("modelPolicy").value)return;
 if(m.mode==="inspect"){
   inspected=m;$("paramTotal").textContent=m.total;$("paramActor").textContent=m.actor;$("paramCritic").textContent=m.critic;
   $("architecture").textContent=m.architecture;$("weightLayer").replaceChildren(...m.parameters.map((l,i)=>new Option(l.group+" / "+l.name,String(i))));heatmap();
 }else if(m.mode==="infer"){
   $("inference").textContent=JSON.stringify({policy_sha256:m.policy_sha256,action:m.action,simulation_targets:m.simulation_targets},null,2);
 }else if(m.mode==="export"){
   $("exportReport").textContent=JSON.stringify({status:m.status,directory:m.directory,samples:m.samples,max_abs_error:m.max_abs_error,atol:m.atol,latency_ms_p50:m.latency_ms_p50,latency_ms_p95:m.latency_ms_p95,policy_sha256:m.policy_sha256},null,2);
 }
 $("modelStatus").textContent=m.mode+" · "+m.scope+" · "+m.policy_run+" · "+m.policy_sha256.slice(0,12);
}
async function pollModel(){
 try{const res=await fetch("/api/model",{cache:"no-store"});if(!res.ok)throw Error("HTTP");const r=await res.json();if(r.data&&r.run!==modelSeen&&r.data.policy_run===$("modelPolicy").value){modelSeen=r.run;showModel(r);}}
 catch(e){$("modelStatus").textContent="模型报告读取失败";}
 finally{setTimeout(pollModel,1500);}
}
pollModel();
const domainDescriptions={nominal:"标称环境：不加入随机扰动",mild:"底盘质量 ±10%，载荷 ±20%，指令延迟 0–50 ms，位置噪声 σ 0–3 mm",stress:"底盘质量 ±20%，载荷 ±50%，指令延迟 0–100 ms，位置噪声 σ 0–10 mm"};
$("domain").onchange=()=>{$("domainRanges").textContent=domainDescriptions[$("domain").value];};
let stm32Seen=null;
function traceGraph(id,rows,keys,colors,unit){
 const c=$(id),x=c.getContext("2d"),w=c.width,h=c.height;x.clearRect(0,0,w,h);
 if(!rows.length)return;
 const values=rows.flatMap(r=>keys.map(k=>r[k])),lo=Math.min(0,...values),hi=Math.max(1,...values),span=hi-lo;
 const end=Math.max(1,rows.at(-1).time_ms);
 x.font="13px sans-serif";
 for(let i=0;i<=4;i++){const y=30+i*(h-55)/4;x.strokeStyle="#27272a";x.beginPath();x.moveTo(65,y);x.lineTo(w-15,y);x.stroke();x.fillStyle="#a1a1aa";x.fillText(fmt(hi-span*i/4,1),5,y+4);}
 keys.forEach((key,i)=>{x.strokeStyle=colors[i];x.fillStyle=colors[i];x.fillText(key,65+i*(w-70)/keys.length,16);x.beginPath();rows.forEach((r,j)=>{const px=65+r.time_ms/end*(w-80),py=30+(hi-r[key])/span*(h-55);j?x.lineTo(px,py):x.moveTo(px,py);});x.stroke();});
 x.fillStyle="#a1a1aa";x.fillText(unit+" · 0–"+fmt(end/1000,2)+" s",65,h-5);
}
async function pollStm32(){
 try{
  const res=await fetch("/api/stm32",{cache:"no-store"});if(!res.ok)throw Error("HTTP");const r=await res.json();
  if(!r.data&&r.run!==stm32Seen){stm32Seen=null;for(const id of ["motorChart","servoChart","pwmChart","liftChart","silDutyChart"]){const c=$(id);c.getContext("2d").clearRect(0,0,c.width,c.height);}$("stm32Report").textContent="等待本次抓取演示完成";}
  if(r.data&&r.run!==stm32Seen){stm32Seen=r.run;const d=r.data,rows=d.preview;
   traceGraph("motorChart",rows,["lf_feedback_pps","rf_feedback_pps","lb_feedback_pps","rb_feedback_pps"],["#818cf8","#34d399","#fbbf24","#f87171"],"pulse/s");
   traceGraph("silDutyChart",d.source==="ORIGINAL_C_SIL"?rows:[],["lf_duty","rf_duty","lb_duty","rb_duty"],["#818cf8","#34d399","#fbbf24","#f87171"],"signed duty");
   traceGraph("servoChart",rows,["servo1_target_deg","servo1_equivalent_deg"],["#818cf8","#34d399"],"deg");
   traceGraph("pwmChart",rows,["servo1_target_pwm_us"],["#fbbf24"],"us");
   traceGraph("liftChart",rows,["lift_relative_mm","lift_target_relative_mm"],["#818cf8","#34d399"],"mm");
   const {preview,...meta}=d;$("stm32Report").textContent=JSON.stringify(meta,null,2);
  }
 }catch(e){$("stm32Report").textContent="仿真数据读取失败";}
 finally{setTimeout(pollStm32,1500);}
}
pollStm32();
function controls(){
  for(const id of ["start","demo","silDemo","silPolicy","check","preview","evaluate","play","nativePlay","benchmark","benchPolicy","benchN","benchSeed","modelPolicy","inspectModel","inferModel","exportModel","budget","seed","episodes","policy","domain","evalDomain"]) $(id).disabled=busy||pending;
  for(const b of document.querySelectorAll(".stop"))b.disabled=!busy||pending;
  if(!$("modelPolicy").value)for(const id of ["inspectModel","inferModel","exportModel"])$(id).disabled=true;
  for(const input of obsInputs)input.disabled=busy||pending;
  if(!$("benchPolicy").value)$("benchmark").disabled=true;
  if(!$("policy").value){$("evaluate").disabled=true;$("play").disabled=true;$("nativePlay").disabled=true;$("silPolicy").disabled=true;}
}
const profileNames={nominal:"标准",noise:"定位噪声",response:"指令衰减/延迟",combined:"综合干扰"};
function renderBenchmark(b){
  const c=$("benchChart"),x=c.getContext("2d"),w=c.width,h=c.height;
  x.clearRect(0,0,w,h);x.font="14px sans-serif";
  if(!b){$("benchStatus").textContent="尚无实验结果";$("benchRows").replaceChildren();x.fillStyle="#a1a1aa";x.fillText("等待实际配对评估结果",20,35);return;}
  $("benchStatus").textContent=b.state+" · "+b.completed+" / "+b.total+" 回合 · seed "+b.seed_start+" · 策略 "+(b.policy_run||"—");
  const rows=b.cases;
  $("benchRows").replaceChildren(...rows.map(r=>{
    const tr=document.createElement("tr");
    const ci=r.ci95?" ["+pct(r.ci95[0])+", "+pct(r.ci95[1])+"]":"";
    for(const v of [profileNames[r.profile],r.controller==="ppo"?"PPO":"预设反馈",r.n,pct(r.success_rate)+ci,fmt(r.mean_success_s,2),fmt(r.mean_grasp_error_mm,2)+" (n="+r.grasp_n+")",fmt(r.mean_return,2)]){
      const td=document.createElement("td");td.textContent=v;tr.append(td);
    }return tr;
  }));
  const left=145,span=w-left-75;
  for(let i=0;i<=5;i++){const p=left+span*i/5;x.strokeStyle="#27272a";x.beginPath();x.moveTo(p,32);x.lineTo(p,h-30);x.stroke();x.fillStyle="#a1a1aa";x.fillText(i*20+"%",p-10,h-10);}
  x.fillStyle="#818cf8";x.fillText("预设反馈",left,18);x.fillStyle="#34d399";x.fillText("PPO",left+115,18);
  Object.keys(profileNames).forEach((name,i)=>{
    const y=46+i*67;x.fillStyle="#d4d4d8";x.fillText(profileNames[name],8,y+15);
    ["scripted","ppo"].forEach((k,j)=>{
      const r=rows.find(z=>z.profile===name&&z.controller===k),yy=y+j*23;
      if(!r||!Number.isFinite(r.success_rate))return;
      x.fillStyle=j?"#34d399":"#818cf8";x.fillRect(left,yy,span*r.success_rate,14);
      if(r.ci95){const a=left+span*r.ci95[0],b=left+span*r.ci95[1];x.strokeStyle="#fafafa";x.beginPath();x.moveTo(a,yy+7);x.lineTo(b,yy+7);x.moveTo(a,yy+3);x.lineTo(a,yy+11);x.moveTo(b,yy+3);x.lineTo(b,yy+11);x.stroke();}
      x.fillStyle="#d4d4d8";x.fillText(pct(r.success_rate),w-65,yy+12);
    });
  });
}
function render(s){
  busy=["RUNNING","STOPPING"].includes(s.state);
  $("state").textContent=s.state+(s.mode?" / "+s.mode.toUpperCase():"");
  const t=s.telemetry;
  const d=s.domain_demo|| (t?{profile:t.domain_profile||"nominal",sample:t.active_domain||{}}:null);
  $("domainActive").textContent=d?JSON.stringify(d,null,2):"等待仿真";
  $("steps").textContent=t?t.steps.toLocaleString()+" / "+t.budget.toLocaleString():"—";
  $("progress").style.width=t?Math.min(100,t.steps/t.budget*100)+"%":"0%";
  $("success").textContent=pct(t?.success_rate);$("samples").textContent=t?t.sample_count+" 回合样本":"暂无样本";
  $("reward").textContent=fmt(t?.mean_return,2);$("fps").textContent=fmt(t?.fps,0);
  const rows=t?.history||[];
  graph("rewardChart",rows.map(r=>r.r),"#818cf8");
  graph("successChart",rows.map((r,i)=>{const a=rows.slice(Math.max(0,i-19),i+1);return a.filter(z=>z.success).length/a.length;}),"#34d399",[0,1]);
  const prev=$("policy").value, choices=s.runs.filter(r=>r.policy);
  const select=$("policy");
  if(Array.from(select.options).map(o=>o.value).join()!==choices.map(r=>r.id).join()){
    select.replaceChildren(...choices.map(r=>new Option(r.id,r.id)));
    if(choices.some(r=>r.id===prev))select.value=prev;
  }
  const bs=$("benchPolicy"),bp=bs.value;
  if(Array.from(bs.options).map(o=>o.value).join()!==choices.map(r=>r.id).join()){
    bs.replaceChildren(...choices.map(r=>new Option(r.id,r.id)));if(choices.some(r=>r.id===bp))bs.value=bp;
  }
  const ms=$("modelPolicy"),mp=ms.value;
  if(Array.from(ms.options).map(o=>o.value).join()!==choices.map(r=>r.id).join()){
    ms.replaceChildren(...choices.map(r=>new Option(r.id,r.id)));if(choices.some(r=>r.id===mp))ms.value=mp;
    if(ms.value!==mp)clearModel();
  }
  if(["inspect","infer","export"].includes(s.mode)&&["RUNNING","STOPPING","FAILED","STOPPED"].includes(s.state))$("modelStatus").textContent=s.mode+" · "+s.state+" · 详见运行日志";
  renderBenchmark(s.mode==="benchmark"?s.benchmark:s.runs.find(r=>r.benchmark)?.benchmark);
  $("runRows").replaceChildren(...s.runs.map(r=>{const tr=document.createElement("tr");for(const v of [r.id,r.config.mode,r.config.seed,r.config.steps,r.policy?"policy.zip":"—"]){const td=document.createElement("td");td.textContent=v;tr.append(td);}return tr;}));
  const e=s.evaluation||s.runs.find(r=>r.evaluation)?.evaluation;
  $("evalResult").textContent=e?"策略 "+(e.policy_run||"—")+" · "+(e.domain_profile||"nominal")+"\n回合 "+e.completed+"/"+e.requested+"\n成功率 "+pct(e.success_rate)+"\n平均回报 "+fmt(e.mean_return,2):"尚无评估结果";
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
const config=mode=>({mode,steps:Number($("budget").value),seed:mode==="evaluate"?1000:Number($("seed").value),episodes:Number($("episodes").value),domain:mode==="evaluate"?$("evalDomain").value: ["train","demo"].includes(mode)?$("domain").value:"nominal"});
$("start").onclick=()=>{returnLive();command("/api/start",config("train"));};
$("silDemo").onclick=()=>{returnLive();command("/api/start",config("sil"));};
$("silPolicy").onclick=()=>{returnLive();document.querySelector('nav button[data-page="train"]').click();command("/api/start",{...config("sil"),policy:$("policy").value});};
$("demo").onclick=()=>{returnLive();command("/api/start",config("demo"));};
$("check").onclick=()=>command("/api/start",config("check"));
$("preview").onclick=()=>command("/api/start",config("view"));
function modelCommand(mode,extra={}){
 $("modelStatus").textContent=mode+" · 请求中";
 if(mode==="inspect"){inspected=null;$("weightLayer").replaceChildren();heatmap();for(const id of ["paramTotal","paramActor","paramCritic"])$(id).textContent="—";$("weightStats").textContent="读取中";$("architecture").textContent="";}
 if(mode==="infer")$("inference").textContent="计算中";
 if(mode==="export")$("exportReport").textContent="导出与校验中";
 command("/api/start",{...config(mode),policy:$("modelPolicy").value,...extra});
}
$("inspectModel").onclick=()=>modelCommand("inspect");
$("inferModel").onclick=()=>{if(obsInputs.some(i=>i.value.trim()===""||!Number.isFinite(Number(i.value)))){alert("请输入19个有限数值");return;}modelCommand("infer",{observation:obsInputs.map(i=>Number(i.value))});};
$("exportModel").onclick=()=>modelCommand("export");
$("benchmark").onclick=()=>command("/api/start",{...config("benchmark"),policy:$("benchPolicy").value,seed:Number($("benchSeed").value),episodes:Number($("benchN").value)});
$("evaluate").onclick=()=>command("/api/start",{...config("evaluate"),policy:$("policy").value});
$("play").onclick=()=>{returnLive();document.querySelector('nav button[data-page="train"]').click();command("/api/start",{...config("demo"),policy:$("policy").value});};
$("nativePlay").onclick=()=>command("/api/start",{...config("view"),policy:$("policy").value});
for(const b of document.querySelectorAll(".stop"))b.onclick=()=>command("/api/stop",{});
(async()=>{try{token=(await (await fetch("/api/session")).json()).token;await poll();}catch(e){$("state").textContent="OFFLINE";busy=true;controls();}})();
