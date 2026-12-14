"use strict";
// CPU perspective projection of actual MuJoCo box/cylinder meshes; no CDN or GL.
const CarScene3D = (() => {
  const add=(a,b)=>a.map((v,i)=>v+b[i]), sub=(a,b)=>a.map((v,i)=>v-b[i]);
  const mul=(a,k)=>a.map(v=>v*k), dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);
  const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  const unit=a=>mul(a,1/(Math.hypot(...a)||1));
  const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
  function world(g,p){return add(g.pos,[dot(g.mat.slice(0,3),p),dot(g.mat.slice(3,6),p),dot(g.mat.slice(6,9),p)]);}
  function mesh(g){
    const [a,b,c]=g.size;
    if(g.kind==="box"){
      const v=[[-a,-b,-c],[a,-b,-c],[a,b,-c],[-a,b,-c],[-a,-b,c],[a,-b,c],[a,b,c],[-a,b,c]].map(p=>world(g,p));
      return [[0,3,2,1],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]].map(f=>f.map(i=>v[i]));
    }
    if(g.kind==="cylinder"){
      const n=24, ring=z=>Array.from({length:n},(_,i)=>world(g,[a*Math.cos(i*2*Math.PI/n),a*Math.sin(i*2*Math.PI/n),z]));
      const low=ring(-b), high=ring(b);
      return [low.slice().reverse(),high,...low.map((p,i)=>[p,low[(i+1)%n],high[(i+1)%n],high[i]])];
    }
    return [];
  }
  class View {
    constructor(canvas){
      this.canvas=canvas;this.ctx=canvas.getContext("2d");this.frame=null;this.reset();
      let drag=null;
      canvas.addEventListener("contextmenu",e=>e.preventDefault());
      canvas.addEventListener("pointerdown",e=>{drag={x:e.clientX,y:e.clientY,pan:e.button===2||e.shiftKey};canvas.setPointerCapture(e.pointerId);});
      canvas.addEventListener("pointermove",e=>{
        if(!drag)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;
        if(drag.pan){const basis=this.basis();this.target=add(this.target,add(mul(basis.right,-dx*this.distance/400),mul(basis.up,dy*this.distance/400)));this.follow=false;}
        else{this.az-=dx*.009;this.el=clamp(this.el+dy*.009,.08,1.45);}
        drag.x=e.clientX;drag.y=e.clientY;this.draw();
      });
      for(const name of ["pointerup","pointercancel","lostpointercapture"])canvas.addEventListener(name,()=>{drag=null;});
      canvas.addEventListener("wheel",e=>{e.preventDefault();this.distance=clamp(this.distance*Math.exp(e.deltaY*.001),.48,7);this.draw();},{passive:false});
    }
    reset(){this.field=null;this.az=-.9;this.el=.62;this.distance=1.05;this.target=[.55,.4,.08];this.follow=true;if(this.frame)this.focus();else this.draw();}
    focus(){this.field=null;if(this.frame)this.target=add(this.frame.base,[.12,0,.10]);this.draw();}
    fieldOverview(zones){this.field=zones;this.follow=false;this.target=[1.2,1.2,0];this.az=-Math.PI/2;this.el=1.25;this.distance=4.8;this.draw();}
    basis(){const offset=[Math.cos(this.el)*Math.cos(this.az),Math.cos(this.el)*Math.sin(this.az),Math.sin(this.el)];const eye=add(this.target,mul(offset,this.distance)),forward=unit(sub(this.target,eye)),right=unit(cross(forward,[0,0,1])),up=cross(right,forward);return {eye,forward,right,up};}
    set(frame){this.frame=frame;if(frame&&this.follow)this.target=add(frame.base,[.12,0,.10]);this.draw();}
    draw(){
      const x=this.ctx,w=this.canvas.width,h=this.canvas.height; x.clearRect(0,0,w,h);
      x.fillStyle="#101014";x.fillRect(0,0,w,h);
      const {eye,forward,right,up}=this.basis(), focal=h*.95;
      const project=p=>{const d=sub(p,eye),z=dot(d,forward);return z>.025?[w/2+focal*dot(d,right)/z,h/2-focal*dot(d,up)/z,z]:null;};
      const line=(a,b,color)=>{const p=project(a),q=project(b);if(!p||!q)return;x.strokeStyle=color;x.lineWidth=1;x.beginPath();x.moveTo(p[0],p[1]);x.lineTo(q[0],q[1]);x.stroke();};
      if(this.field){
        // Flat reference markings only, not MuJoCo collision geometry.
        const tile=(points,color)=>{const p=points.map(project);if(p.some(v=>!v))return;x.beginPath();p.forEach((v,i)=>i?x.lineTo(v[0],v[1]):x.moveTo(v[0],v[1]));x.closePath();x.fillStyle=color;x.fill();};
        const rect=(r,color)=>tile([[r[0],r[1],0],[r[2],r[1],0],[r[2],r[3],0],[r[0],r[3],0]],color);
        rect([0,0,2.4,2.4],"#55565b");
        for(const r of this.field.yellow)rect(r,"#d8cc58");
        for(const r of this.field.blue)rect(r,"#315cda");
        for(const r of this.field.work)rect(r,"#e6e6e6");
        const circle=(cx,cy,r,color)=>tile(Array.from({length:40},(_,i)=>[cx+r*Math.cos(i*Math.PI/20),cy+r*Math.sin(i*Math.PI/20),0]),color);
        const d=this.field.raw_disk;circle(...d.center,d.radius,"#fff1cb");
        for(const [cx,cy,color] of [...this.field.storage_rings,...this.field.process_rings]){circle(cx,cy,.03,color);circle(cx,cy,.021,"#e6e6e6");}
      }
      for(let i=0;i<=24;i++){const v=i/10;line([v,0,0],[v,2.4,0],i%5===0?"#52525b":"#27272a");line([0,v,0],[2.4,v,0],i%5===0?"#52525b":"#27272a");}
      if(this.field){x.fillStyle="#fafafa";x.font="15px sans-serif";x.fillText("赛场参考层 · 非物理约束",14,48);}
      if(!this.frame){if(!this.field){x.fillStyle="#a1a1aa";x.font="18px sans-serif";x.fillText("启动抓取演示或训练以加载 MuJoCo 模型",25,35);}return;}
      const faces=[];
      for(const g of this.frame.solids){
        for(const face of mesh(g)){
          const normal=unit(cross(sub(face[1],face[0]),sub(face[2],face[0])));
          const center=mul(face.reduce(add,[0,0,0]),1/face.length);
          if(dot(normal,sub(eye,center))<=0)continue;
          const p=face.map(project);if(p.some(v=>!v))continue;
          const shade=.55+.45*Math.max(0,dot(normal,unit([-.4,-.5,1])));
          const color="rgb("+g.rgba.slice(0,3).map(v=>Math.round(clamp(v*shade,0,1)*255)).join(",")+")";
          faces.push({p,color,z:p.reduce((s,v)=>s+v[2],0)/p.length});
        }
      }
      faces.sort((a,b)=>b.z-a.z);
      for(const face of faces){x.beginPath();face.p.forEach((p,i)=>i?x.lineTo(p[0],p[1]):x.moveTo(p[0],p[1]));x.closePath();x.fillStyle=face.color;x.fill();x.strokeStyle="#ffffff15";x.stroke();}
      x.fillStyle="#e4e4e7";x.font="15px sans-serif";x.fillText(this.frame.source+" | "+this.frame.time.toFixed(2)+" s",14,24);
    }
  }
  return {View,mesh,world};
})();
if(typeof module!=="undefined")module.exports=CarScene3D;
