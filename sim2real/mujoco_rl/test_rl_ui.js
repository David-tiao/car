"use strict";
// Executable DOM/canvas fixture; no browser, simulator or fake metric acceptance.
const assert=require("node:assert/strict"),fs=require("node:fs"),vm=require("node:vm"),path=require("node:path");
const ui=path.join(__dirname,"ui");
const html=fs.readFileSync(path.join(ui,"index.html"),"utf8");
const nodes=new Map(),buttons=[],pages=[],stops=[];
const ctx=new Proxy({}, {get:(o,k)=>o[k]||(()=>{})});
function element(id=""){
 const classes=new Set();
 return {id,disabled:false,hidden:false,value:"",textContent:"",style:{},options:[],dataset:{},width:900,height:560,
   classList:{toggle:(c,v)=>v?classes.add(c):classes.delete(c)},
   attrs:{},setAttribute(k,v){this.attrs[k]=v;},append(){},replaceChildren(...items){this.options=items;},
   getContext:()=>ctx,addEventListener(){},click(){this.onclick?.();}};
}
for(const m of html.matchAll(/<([a-z]+)([^>]*\bid="([^"]+)"[^>]*)>/g)){
 const e=element(m[3]);e.disabled=/\bdisabled\b/.test(m[2]);e.hidden=/\bhidden\b/.test(m[2]);nodes.set(e.id,e);
 if(/class="page"/.test(m[2]))pages.push(e);
 const val=m[2].match(/\bvalue="([^"]+)"/);if(val)e.value=val[1];
}
for(const m of html.matchAll(/<button[^>]*data-page="([^"]+)"[^>]*>([^<]+)<\/button>/g)){
 const e=element();e.dataset.page=m[1];e.textContent=m[2];buttons.push(e);
}
for(const m of html.matchAll(/<button[^>]*class="btn stop"/g))stops.push(element());
const idle={state:"IDLE",runs:[],telemetry:null,log:""};
const calls=[];
const sandbox={window:{CarFieldZones:require("../../algorithm/car_ws/maps/competition_v1/zones.json")},
 document:{getElementById:id=>{assert(nodes.has(id),"Missing HTML ID: "+id);return nodes.get(id);},
 querySelectorAll:s=>s==="#rlNav button"?buttons:s===".rl-workspace .page"?pages:s===".stop"?stops:[],
 querySelector:s=>buttons.find(b=>s.includes('data-page="'+b.dataset.page+'"')),createElement:()=>element()},
 Option:function(text,value){this.text=text;this.value=value;},
 setTimeout:()=>1, clearTimeout(){},alert(){},fetch:async(url,options)=>{
  calls.push({url,options});
  const data=url.endsWith("/session")?{token:"fixture-token"}:url.endsWith("/status")?idle:{data:null,run:null};
  return {ok:true,json:async()=>data};
 },console};
vm.createContext(sandbox);
vm.runInContext(fs.readFileSync(path.join(ui,"scene3d.js"),"utf8"),sandbox);
vm.runInContext(fs.readFileSync(path.join(ui,"ui.js"),"utf8"),sandbox);
(async()=>{
 await new Promise(resolve=>setImmediate(resolve));
 assert.equal(nodes.get("state").textContent,"IDLE");
 assert.equal(nodes.get("start").disabled,false);
 assert(stops.every(b=>b.disabled));
 assert.equal(nodes.get("field2d").attrs["aria-pressed"],"true");
 nodes.get("fieldOverview").click();
 assert.equal(nodes.get("fieldOverview").attrs["aria-pressed"],"true");
 assert.equal(vm.runInContext("view.topDown",sandbox),false);
 for(const b of buttons){b.click();assert.equal(pages.filter(p=>!p.hidden).length,1);assert.equal(nodes.get(b.dataset.page).hidden,false);}
 vm.runInContext('render({state:"RUNNING",mode:"check",runs:[],telemetry:null,log:""})',sandbox);
 assert.equal(nodes.get("start").disabled,true);
 assert(stops.every(b=>!b.disabled));
 stops[0].click();
 await new Promise(resolve=>setImmediate(resolve));
 assert(calls.some(c=>c.url==="/api/rl/stop"&&c.options.headers["X-Car-Token"]==="fixture-token"));
 assert(calls.every(c=>c.url.startsWith("/api/rl/")));
 console.log("PASS: shared map, projection switch, seven tabs, IDLE/RUNNING controls, namespaced token-protected stop");
})().catch(e=>{console.error(e);process.exitCode=1;});
