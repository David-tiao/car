"use strict";
const assert=require("node:assert/strict");
const {mesh,world}=require("./ui/scene3d.js");
const g={kind:"box",size:[1,2,3],pos:[4,5,6],mat:[0,-1,0,1,0,0,0,0,1]};
assert.deepEqual(world(g,[1,2,3]),[2,6,9]);
assert.equal(mesh(g).length,6);
assert.equal(mesh({...g,kind:"cylinder",size:[.04,.015,0]}).length,26);
assert.equal(mesh({...g,kind:"unknown"}).length,0);
console.log("PASS: world transform, box and cylinder geometry");
