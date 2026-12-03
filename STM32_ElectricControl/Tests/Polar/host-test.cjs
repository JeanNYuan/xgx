const assert=require('assert/strict'),path=require('path'),P=require(path.resolve(__dirname,'../../DebugHost/protocol.js')),M=require(path.resolve(__dirname,'../../DebugHost/mission-protocol.js'));
assert.equal(P.motorToWorld(-3.14),180);assert(Math.abs(P.motorToWorld(-1.5)-273.9650786)<.00001);assert(Math.abs(P.motorToWorld(-1)-302.612968)<.00001);
assert.throws(()=>P.worldToPosition(0),/范围/);assert(Math.abs(P.worldToPosition(180)+3.14)<1e-8);assert(Math.abs(P.worldToPosition(-86.0349214)+1.5)<1e-7);
for(let i=0;i<=400;i++){const q=-5+i*.01;assert(Math.abs(P.worldToPosition(P.motorToWorld(q))-q)<1e-6);}
for(const q of [-5,-1])assert.equal(new DataView(P.command(1,6,{position:q,velocity:10}).buffer).getFloat32(22,true),q);
for(const q of [0,-.9,-5.1,NaN,Infinity])assert.throws(()=>P.command(1,6,{position:q,velocity:10}));
assert.throws(()=>P.worldToPosition(180,{reference:-3.14,angle:180,direction:1,valid:false}),/失效/);
const base={type:2,device:0,target:0,speed:10,timeout:15000,duration:0};assert.throws(()=>M.step(0,0,base,M.defaults()),/范围/);assert.doesNotThrow(()=>M.step(0,0,{...base,target:-5},M.defaults()));
const p=new Uint8Array(104),v=new DataView(p.buffer);v.setUint32(0,1,true);v.setUint32(12,257,true);[-3.14,180,1,-5,-1,273.9656,0,0,0,0].forEach((x,i)=>v.setFloat32(16+i*4,x,true));const frames=[],parser=new P.Parser(f=>frames.push(f));const b=P.frame(40,1,p);parser.push(b.slice(0,7));parser.push(b.slice(7));assert.equal(frames.length,1);const sample=P.poseTelemetry(frames[0].payload);assert(sample.valid&&sample.flags===257);assert(Math.abs(sample.theta-273.9656)<.001);assert(!sample.axes[0].calibrated&&!sample.axes[1].calibrated);
console.log('PASS: host hard limits, world angle/back180/CCW mapping, 401 roundtrips, unreachable and uncalibrated guards, action group rejection and fragmented coordinate telemetry');
