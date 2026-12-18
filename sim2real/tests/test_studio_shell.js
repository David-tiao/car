"use strict";
const assert=require("node:assert/strict"),fs=require("node:fs"),vm=require("node:vm"),path=require("node:path");
const code=fs.readFileSync(path.join(__dirname,"../web/studio_shell.js"),"utf8");
for(const [workspace,mode,legacy,expected] of [
 ["","sim",false,"/sim"],["","test",false,"/test"],["","real",false,"/real"],["","keyboard",false,"/keyboard"],
 ["mujoco","rl",false,"/rl"],["","sim",true,"/rl_compare.html"],["bluetooth","sim",true,"/bluetooth.html"]]){
 const nodes=[];
 const node=(tag)=>({tag,children:[],dataset:{},attrs:{},className:"",classList:{contains:()=>false,add(){}},
  append(...x){this.children.push(...x);},prepend(...x){this.children.unshift(...x);},
  setAttribute(k,v){this.attrs[k]=v;},querySelector:()=>null,matches:s=>legacy&&s===".studio"});
 const body=node("body"),shell=node("main");shell.dataset.workspace=workspace;
 const doc={body,readyState:"complete",createElement:t=>{let n=node(t);nodes.push(n);return n;},
  createElementNS:(ns,t)=>{let n=node(t);n.namespaceURI=ns;return n;},getElementById:()=>null,
  querySelector:s=>s===".app-shell, .studio"?shell:s===".compact-workspace"&&!legacy&&workspace!=="mujoco"?{}:null};
 vm.runInNewContext(code,{document:doc,window:{CarWebMode:{mode}}});
 const links=nodes.filter(n=>n.tag==="a");
 assert.equal(links.length,7);
 assert.deepEqual(links.filter(n=>n.attrs["aria-current"]==="page").map(n=>n.href),[expected]);
 assert(links.some(n=>n.href==="/rl"));assert(links.some(n=>n.href==="/rl_compare.html"));assert(links.some(n=>n.href==="/bluetooth.html"));
}
console.log("PASS: seven Car Studio routes, exact active workspace, existing comparator and BT10 preserved");
