/* Bounded, source-specific telemetry analysis. No tuning or transmit authority. */
(function(root){
"use strict";
const WHEELS=["FL","FR","RL","RR"];
class Telemetry {
 constructor(){this.rows=[[],[],[]];this.seq=Array.from({length:4},()=>({last:null,gaps:0,duplicates:0,reorders:0}));}
 record(r){
 if(r.type==="meta")return;
 let k,target,actual;
 if(r.type==="ulog"){k=0;target=[26,34,35,36].map(i=>r.values[i]);actual=r.values.slice(27,31);}
 else {
 const q=this.seq[r.kind-1],s=r.seq;
 if(s!==null){if(q.last!==null){const delta=(s-q.last+65536)%65536;if(delta===0)q.duplicates++;else if(delta>32768)q.reorders++;else{q.gaps+=delta-1;q.last=s;}}else q.last=s;}
 if(r.kind>2)return;k=r.kind;target=[0,3,6,9].map(i=>r.values[i]);actual=[1,4,7,10].map(i=>r.values[i]);
 }
 const a=this.rows[k];a.push({ms:r.ms,target,actual});if(a.length>1000)a.shift();
 }
}
function metrics(rows){return WHEELS.map((wheel,k)=>{
 if(!rows.length)return {wheel,n:0,rms:null,mae:null,peak:null,bias:null};
 let ss=0,abs=0,peak=0,sum=0;
 for(const r of rows){const e=r.target[k]-r.actual[k];ss+=e*e;abs+=Math.abs(e);peak=Math.max(peak,Math.abs(e));sum+=e;}
 const n=rows.length;return {wheel,n,rms:Math.sqrt(ss/n),mae:abs/n,peak,bias:sum/n};
 });}
function csv(chunks,kind){
 const parts=[],names=WHEELS.flatMap(w=>[w+"_target",w+"_actual",w+"_output"]);
 if(kind==="pid")parts.push("kind,seq,timestamp_ms,"+names.join(",")+"\n");
 const d=new root.CarBT10.Decoder(r=>{if(kind==="ulog"&&r.type==="ulog")parts.push(r.line+"\n");if(kind==="pid"&&r.type==="pid"&&(r.kind===1||r.kind===2))parts.push([r.kind,r.seq??"",r.ms,...r.values].join(",")+"\n");});
 for(const c of chunks)d.feed(c);return parts;
}
root.CarBT10Analysis={Telemetry,metrics,csv,WHEELS};
})(globalThis);
