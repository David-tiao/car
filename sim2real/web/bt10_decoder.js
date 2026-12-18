/* BT10 documented wire protocol, original implementation, receive only. */
(function(root){
"use strict";
const sizes={1:36,2:36,3:16,4:20};
function crc16(bytes){let c=65535;for(const b of bytes){c^=b<<8;for(let j=0;j<8;j++)c=((c&32768)?(c<<1)^4129:c<<1)&65535;}return c;}
class Decoder{
 constructor(cb){this.cb=cb;this.pending=new Uint8Array();this.errors=0;this.discard=false;}
 feed(chunk){
 const d=new Uint8Array(this.pending.length+chunk.length);d.set(this.pending);d.set(chunk,this.pending.length);let i=0;
 while(i<d.length){
 if(this.discard){while(i<d.length&&d[i]!==165&&d[i]!==10)i++;if(i===d.length)break;this.discard=false;if(d[i]===10){i++;continue;}}
 if(d[i]===165){
 if(d.length-i<2)break;
 if(d[i+1]!==90){this.errors++;i++;this.discard=true;continue;}
 if(d.length-i<4)break;
 const k=d[i+3],n=sizes[k];if(d[i+2]!==1||!n){this.errors++;i++;this.discard=true;continue;}
 if(d.length-i<n)break;
 const f=d.subarray(i,i+n),v=new DataView(f.buffer,f.byteOffset,n);
 if(crc16(f.subarray(2,n-2))!==v.getUint16(n-2,true)){this.errors++;i++;this.discard=true;continue;}
 const values=[];for(let j=10;j<n-2;j+=2)values.push(v.getInt16(j,true)/(k===3?100:10));
 this.cb({type:"pid",kind:k,seq:v.getUint16(4,true),ms:v.getUint32(6,true),values});i+=n;continue;
 }
 let j=i;while(j<d.length&&d[j]!==10&&d[j]!==165&&j-i<=4096)j++;
 if(j-i>4096){this.errors++;i=j;this.discard=true;continue;}
 if(j===d.length)break;
 if(d[j]===165){this.errors++;i=j;continue;}
 const bytes=d.subarray(i,j);i=j+1;
 if(bytes.some(b=>b!==13&&(b<32||b>126))){this.errors++;continue;}
 const line=String.fromCharCode(...bytes).trim();if(!line)continue;
 if(line.startsWith("#BTLOG,")){
 const f=line.split(","),live=f[1]==="PID_LIVE",cache=f[1]==="PID";
 if(live||cache){
 const fields=f.slice(live?3:2),values=fields.map(Number),seq=live?Number(f[2]):null;
 if(fields.length!==13||fields.some(x=>!x.trim())||!values.every(Number.isFinite)||!Number.isInteger(values[0])||values[0]<0||values[0]>4294967295||(live&&(!f[2].trim()||!Number.isInteger(seq)||seq<0||seq>65535))){this.errors++;continue;}
 this.cb({type:"pid",kind:live?1:2,seq,ms:values[0],values:values.slice(1)});continue;
 }
 this.cb({type:"meta",line});continue;
 }if(line.startsWith("#"))continue;
 const fields=line.split(",").map(s=>s.trim());const values=fields.map(Number);
 if(fields.length!==43||fields.some(s=>!/^[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?$/.test(s))||!values.every(Number.isFinite)||!Number.isInteger(values[4])||values[4]<0||values[4]>4294967295){this.errors++;continue;}
 this.cb({type:"ulog",ms:values[4],values,line});
 }
 this.pending=d.slice(i);
 }
}
root.CarBT10={Decoder,crc16};
})(globalThis);
