/* Creative ornament only: Canvas 2D projected geometry, no telemetry or control I/O. */
(() => {
  'use strict';
  const W=320,H=360,TAU=Math.PI*2,STEP=1000/24;
  const names=['粒子球','轨道环','星系'];
  const colors=['#a38bff','#55d8e9','#ed9be5'];
  const dots=Array.from({length:360},(_,i)=>{
    const y=1-2*(i+.5)/360,a=i*Math.PI*(3-Math.sqrt(5)),r=Math.sqrt(1-y*y);
    return [r*Math.cos(a),y,r*Math.sin(a)];
  });
  function project(x,y,z,a,b){
    const X=x*Math.cos(a)+z*Math.sin(a),Z=z*Math.cos(a)-x*Math.sin(a);
    const Y=y*Math.cos(b)-Z*Math.sin(b),D=y*Math.sin(b)+Z*Math.cos(b);
    const s=108/(1.8-D*.48);
    return [W/2+X*s,H*.48+Y*s,D];
  }
  class Scene {
    constructor(host,canvas,button,label){
      this.host=host;this.canvas=canvas;this.ctx=canvas.getContext('2d');this.button=button;this.label=label;
      this.mode=0;this.x=0;this.y=0;this.tx=0;this.ty=0;this.t=0;this.last=0;this.frame=0;this.running=false;
      this.reduce=window.matchMedia('(prefers-reduced-motion: reduce)');
      this.desktop=window.matchMedia('(min-width: 901px) and (min-height: 680px)');
      this.tick=this.tick.bind(this);this.sync=this.sync.bind(this);
      if(!this.ctx){host.hidden=true;return;}
      button.addEventListener('click',()=>{this.mode=(this.mode+1)%names.length;this.label.textContent=names[this.mode];this.draw();});
      canvas.addEventListener('pointermove',e=>{if(!this.running||e.pointerType==='touch')return;const r=canvas.getBoundingClientRect();if(!r.width||!r.height)return;this.tx=Math.max(-1,Math.min(1,2*(e.clientX-r.left)/r.width-1));this.ty=Math.max(-1,Math.min(1,2*(e.clientY-r.top)/r.height-1));},{passive:true});
      canvas.addEventListener('pointerleave',()=>{this.tx=this.ty=0;},{passive:true});
      this.observer=new MutationObserver(this.sync);this.observer.observe(document.body,{attributes:true,attributeFilter:['class']});
      document.addEventListener('visibilitychange',this.sync);
      window.addEventListener('pagehide',()=>this.stop());window.addEventListener('pageshow',this.sync);
      for(const q of [this.reduce,this.desktop]){if(q.addEventListener)q.addEventListener('change',this.sync);else q.addListener(this.sync);}
      this.draw();this.sync();
    }
    sync(){const on=!document.hidden&&this.desktop.matches&&!this.reduce.matches&&document.body.classList.contains('cs-motion');if(on&&!this.running){this.running=true;this.last=0;this.frame=requestAnimationFrame(this.tick);}else if(!on&&this.running)this.stop();}
    stop(){this.running=false;cancelAnimationFrame(this.frame);this.frame=0;this.last=0;this.x=this.y=this.tx=this.ty=0;this.draw();}
    tick(now){if(!this.running)return;if(!this.last||now-this.last>=STEP){this.t+=this.last?Math.min(.08,(now-this.last)/1000):0;this.last=now;this.x+=(this.tx-this.x)*.1;this.y+=(this.ty-this.y)*.1;this.draw();}this.frame=requestAnimationFrame(this.tick);}
    point(x,y,r,color,alpha){const g=this.ctx;g.globalAlpha=alpha;g.fillStyle=color;g.beginPath();g.arc(x,y,r,0,TAU);g.fill();}
    draw(){
      const g=this.ctx;if(!g)return;const t=this.t,a=t*.35+this.x*.7,b=-.24+this.y*.42;
      g.clearRect(0,0,W,H);g.globalAlpha=1;
      const bg=g.createRadialGradient(W/2,H*.48,5,W/2,H*.48,150);bg.addColorStop(0,'#272347');bg.addColorStop(.55,'#171d32');bg.addColorStop(1,'#10111800');g.fillStyle=bg;g.fillRect(0,0,W,H);
      // Stars are deterministic artwork, not sensor points.
      for(let i=0;i<46;i++)this.point((i*83+23)%W,(i*127+17)%H,1+(i%3)*.25,colors[i%3],.15+.32*(.5+.5*Math.sin(t*.8+i)));
      if(this.mode===0){
        const p=dots.map(([x,y,z],i)=>{const w=1+.13*Math.sin(7*y+t*1.7+z*2);return [...project(x*w,y*w,z*w,a,b),i];}).sort((p,q)=>p[2]-q[2]);
        for(const [x,y,z,i] of p)this.point(x,y,1.35+(.5+z*.5)*1.5,colors[Math.floor(i/120)],.26+(.5+z*.5)*.65);
      }else if(this.mode===1){
        for(let k=0;k<6;k++){const r=.43+k*.15;g.globalAlpha=.55;g.strokeStyle=colors[k%3];g.lineWidth=1.5;g.beginPath();
          for(let j=0;j<=80;j++){const v=j/80*TAU,p=project(r*Math.cos(v),r*Math.sin(v),.13*Math.sin(v*2+k),a+k*.2,b+.5);if(j===0)g.moveTo(p[0],p[1]);else g.lineTo(p[0],p[1]);}g.stroke();
          const v=t*(.6+k*.18)+k*1.3,p=project(r*Math.cos(v),r*Math.sin(v),.13*Math.sin(v*2+k),a+k*.2,b+.5);this.point(p[0],p[1],4,colors[k%3],1);}
      }else{
        for(let i=0;i<360;i++){const r=.12+1.15*(i%120)/119,v=(i%120)*.065+Math.floor(i/120)*TAU/3+t*.3,p=project(r*Math.cos(v),r*Math.sin(v),.12*Math.sin(i*17),a,b+.8);this.point(p[0],p[1],1.7,colors[Math.floor(i/120)],.25+.7*(1-r/1.4));}
      }
      g.globalAlpha=.45;g.strokeStyle='#6c648b';g.lineWidth=1;g.setLineDash([4,7]);g.beginPath();g.ellipse(W/2,H*.48,133,121,0,0,TAU);g.stroke();g.setLineDash([]);g.globalAlpha=1;
    }
  }
  function mount(){
    const rail=document.querySelector('.cs-rail'),toggle=document.getElementById('cs-motion-toggle');
    if(!rail||!toggle||document.getElementById('cs-creative'))return;
    const host=document.createElement('section');host.id='cs-creative';host.className='cs-creative';host.setAttribute('aria-label','装饰性创意视觉');
    const header=document.createElement('div');header.className='cs-creative-head';header.textContent='CREATIVE ENGINE';
    const canvas=document.createElement('canvas');canvas.width=W;canvas.height=H;canvas.setAttribute('aria-hidden','true');
    const row=document.createElement('div');row.className='cs-creative-row';
    const label=document.createElement('span');label.textContent=names[0];
    const button=document.createElement('button');button.type='button';button.textContent='切换';button.setAttribute('aria-label','切换装饰形态');
    row.append(label,button);const note=document.createElement('small');note.textContent='生成艺术 · 非遥测';host.append(header,canvas,row,note);toggle.before(host);new Scene(host,canvas,button,label);
  }
  if(document.readyState==='loading')document.addEventListener('DOMContentLoaded',mount);else mount();
})();
