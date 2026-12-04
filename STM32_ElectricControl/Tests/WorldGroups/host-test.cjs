const assert=require('assert/strict'),M=require('../../DebugHost/mission-protocol.js');
const profile=M.defaults();
const world={type:6,target:180,speed:10,timeout:15000},height={type:7,device:5,target:30,speed:350,acc:250,timeout:15000},radius={...height,device:6,target:116};
for(const s of [world,height,radius]){const p=M.step(0,0,s,profile),v=new DataView(p.buffer);assert.equal(p[3],s.type);assert.equal(v.getFloat32(8,true),s.target);assert.equal(p[4],s.device??0);}
assert.throws(()=>M.step(0,0,{...world,needsZeroTeach:true},profile));assert.throws(()=>M.step(0,0,{...world,target:360},profile));assert.throws(()=>M.step(0,0,{...world,speed:0},profile));assert.throws(()=>M.step(0,0,{...radius,target:-1},profile));assert.throws(()=>M.step(0,0,{...radius,device:4},profile));assert.throws(()=>M.step(0,0,{...radius,speed:0},profile));
assert.doesNotThrow(()=>M.step(0,0,{...height,target:-5},profile));profile.groups[0].steps=[world,height,radius];M.validateProfile(profile);const h=M.groupHash(profile,0);assert.equal(M.groupHash(JSON.parse(JSON.stringify(profile)),0),h);assert.equal(new DataView(M.step(0,0,{type:2,target:-2,speed:1},profile).buffer).getFloat32(8,true),-2);
console.log('PASS: world/mm wire units, no raw-PPR requirement for calibrated mm, invalid inputs, JSON round-trip/hash and legacy rad');

const a={type:7,device:5,target:30,speed:350},b={type:7,device:6,target:100,speed:350,parallel:true};
assert.doesNotThrow(()=>M.batches([a,b]));assert.equal(M.step(0,1,b,profile)[29],1);
assert.throws(()=>M.batches([{...a,parallel:true}]));assert.throws(()=>M.batches([a,{...a,parallel:true}]));assert.throws(()=>M.batches([a,{type:8,parallel:true}]));
profile.groups[0].steps=[a,b];const parallelHash=M.groupHash(profile,0);profile.groups[0].steps[1].parallel=false;assert.notEqual(M.groupHash(profile,0),parallelHash);
console.log('PASS: parallel wire flag, JSON preservation, device conflicts and confirmation barriers, hash includes batch membership');
