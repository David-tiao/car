/* IndexedDB raw capture segments; atomic segment and metadata commit. */
(function(root){
"use strict";
let opening;
function db(){
 if(!opening)opening=new Promise((resolve,reject)=>{
 const r=indexedDB.open("car-studio-bt10",1);
 r.onupgradeneeded=()=>{r.result.createObjectStore("sessions",{keyPath:"id"});r.result.createObjectStore("segments",{keyPath:["id","index"]});};
 r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error);r.onblocked=()=>reject(Error("日志库被其他标签页阻塞"));
 }).catch(e=>{opening=null;throw e;});return opening;
}
async function append(id,index,bytes,meta){const d=await db();return new Promise((resolve,reject)=>{
 const t=d.transaction(["sessions","segments"],"readwrite");t.oncomplete=resolve;t.onabort=t.onerror=()=>reject(t.error||Error("日志写入失败"));
 t.objectStore("segments").put({id,index,bytes});t.objectStore("sessions").put(meta);
 });}
async function list(){const d=await db();return new Promise((resolve,reject)=>{const r=d.transaction("sessions").objectStore("sessions").getAll();r.onsuccess=()=>resolve(r.result.sort((a,b)=>b.started-a.started));r.onerror=()=>reject(r.error);});}
async function load(id){const d=await db();return new Promise((resolve,reject)=>{
 const t=d.transaction(["sessions","segments"]),m=t.objectStore("sessions").get(id),r=t.objectStore("segments").getAll(IDBKeyRange.bound([id,0],[id,Number.MAX_SAFE_INTEGER]));
 t.oncomplete=()=>{const a=r.result,meta=m.result;if(!meta||a.length!==meta.segments||a.some((x,i)=>x.index!==i)||a.reduce((n,x)=>n+x.bytes.byteLength,0)!==meta.bytes){reject(Error("会话分段不完整"));return;}resolve({meta,chunks:a.map(x=>new Uint8Array(x.bytes))});};t.onabort=t.onerror=()=>reject(t.error||Error("读取失败"));
 });}
async function remove(id){const d=await db();return new Promise((resolve,reject)=>{const t=d.transaction(["sessions","segments"],"readwrite");t.oncomplete=resolve;t.onabort=t.onerror=()=>reject(t.error||Error("删除失败"));t.objectStore("sessions").delete(id);t.objectStore("segments").delete(IDBKeyRange.bound([id,0],[id,Number.MAX_SAFE_INTEGER]));});}
root.CarBT10Archive={append,list,load,remove};
})(globalThis);
