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

assert.equal(M.control(6,{batch:true,index:2})[4],2);assert.equal(M.control(6,{single:true,index:2})[4],1);assert.throws(()=>M.control(6,{batch:true,single:true}));
const fs=require('fs'),vm=require('vm'),source=fs.readFileSync(require('path').resolve(__dirname,'../../DebugHost/action-groups.js'),'utf8');
const rangeCode=source.slice(source.indexOf('function batchRange('),source.indexOf('function run('));
const sandbox={group:()=>({steps:[{},{},{parallel:true},{parallel:true},{}]})};vm.createContext(sandbox);vm.runInContext(rangeCode,sandbox);
assert.deepEqual(JSON.parse(JSON.stringify(sandbox.batchRange(2))),{start:1,end:4});assert.deepEqual(JSON.parse(JSON.stringify(sandbox.batchRange(0))),{start:0,end:1});
const confirmCode=source.slice(source.indexOf('function confirmStepZero('),source.indexOf('function build('));
let allowed=true,saved=0;Object.assign(sandbox,{locked:()=>false,fresh:()=>true,window:{XgxDmZero:{canConfirm:()=>allowed}},M,index:()=>0,profile,changed:()=>saved++,build:()=>{},notify:()=>{}});vm.runInContext(confirmCode,sandbox);
const pendingZero={type:2,target:-1.6,speed:5,needsZeroTeach:true};sandbox.confirmStepZero(pendingZero);assert.equal(pendingZero.target,-1.6);assert(!pendingZero.needsZeroTeach);assert.equal(saved,1);
allowed=false;const unsettled={...pendingZero,needsZeroTeach:true};assert.throws(()=>sandbox.confirmStepZero(unsettled));assert(unsettled.needsZeroTeach);
allowed=true;assert.throws(()=>sandbox.confirmStepZero({...pendingZero,target:13,needsZeroTeach:true}));
console.log('PASS: batch command scope, batch range from middle member, explicit same-value zero confirmation persists only after validation');

const P=require('../../DebugHost/protocol.js');
for(const q of [-12.5,-7,-5,0,1,12.5]){assert(P.dmPositionAllowed(q));assert.doesNotThrow(()=>M.step(0,0,{type:2,target:q,speed:5},profile));assert.doesNotThrow(()=>P.command(1,6,{position:q,velocity:5}));}
for(const q of [-12.6,12.6,NaN,Infinity]){assert(!P.dmPositionAllowed(q));assert.throws(()=>M.step(0,0,{type:2,target:q,speed:5},profile));}
assert(Math.abs(P.worldToPosition(180)+3.14)<1e-5);assert(Math.abs(P.worldToPosition(0)-(-3.14-Math.PI))<1e-5);
console.log('PASS: manual/action-group positive and negative rad beyond old window, encoding boundary validation, world conversion avoids added turns');
