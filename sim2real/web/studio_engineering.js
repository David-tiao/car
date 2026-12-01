/* Engineering visualization: display-only, no I/O. */
(function(root){
"use strict";
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
function plannedProgress(legs,index,distance){
 if(!Array.isArray(legs)||!legs.length||!Number.isInteger(index)||index<0||index>=legs.length||!Number.isFinite(distance)||legs.some(l=>!Number.isFinite(l.length)||l.length<0))return null;
 const total=legs.reduce((s,l)=>s+l.length,0),done=legs.slice(0,index).reduce((s,l)=>s+l.length,0)+clamp(distance,0,legs[index].length);
 return {done,total,ratio:total>0?done/total:0};
}
// Local SVG car points up. Body +x forward, +y left. Illustrative vector length.
function velocityArrow(snapshot,age){
 const v=snapshot?.velocity;
 if(snapshot?.source_type!=="MOCK_KINEMATIC_ONLY"||snapshot.hardware_authorized!==false||snapshot.real_odom!==false||snapshot.frame!=="field_preview_m_not_odom"||snapshot.preview_mode!=="direct"||snapshot.state!=="RUNNING"||snapshot.input_provenance!=="OBSERVED_PC_ROS2_LOCAL_TEST_TWIST"||!Number.isFinite(age)||age<0||age>300||![v?.vx,v?.vy].every(Number.isFinite))return "";
 const mag=Math.hypot(v.vx,v.vy);if(mag<.001)return "";
 const x=-v.vy/mag,y=-v.vx/mag,l=clamp(25+mag*100,28,60),end=[x*l,y*l],b=[x*(l-8),y*(l-8)],q=n=>n.toFixed(2);
 return "M 0 0 L "+end.map(q).join(" ")+" M "+[b[0]-y*5,b[1]+x*5].map(q).join(" ")+" L "+end.map(q).join(" ")+" L "+[b[0]+y*5,b[1]-x*5].map(q).join(" ");
}
function replay(e,step){
 if(!e?.trajectory?.length||!e.goal||!Number.isFinite(step))return null;
 const j=clamp(Math.floor(step),0,e.trajectory.length-1),p=e.trajectory[j];
 let traveled=0;for(let i=1;i<=j;i++){const a=e.trajectory[i-1],b=e.trajectory[i];traveled+=Math.hypot(b[0]-a[0],b[1]-a[1]);}
 return {remaining:Math.hypot(p[0]-e.goal[0],p[1]-e.goal[1]),traveled,ratio:e.steps>0?j/e.steps:0};
}
function sparkline(rows,k,gap){
 const a=rows.slice(-48);if(a.length<2||a.some(r=>!Number.isFinite(r.actual[k])||!Number.isFinite(r.ms)))return "";
 const max=Math.max(1,...a.map(r=>Math.abs(r.actual[k])));return a.map((r,i)=>(i===0||r.ms<=a[i-1].ms||r.ms-a[i-1].ms>gap?"M":"L")+(2+96*i/(a.length-1)).toFixed(2)+" "+(12-10*r.actual[k]/max).toFixed(2)).join(" ");
}
root.CarStudioViz=Object.freeze({plannedProgress,velocityArrow,replay,sparkline});
})(globalThis);
