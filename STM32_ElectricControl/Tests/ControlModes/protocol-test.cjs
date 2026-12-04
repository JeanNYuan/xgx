const assert=require('assert/strict'),path=require('path');
const P=require(path.resolve(__dirname,'../../DebugHost/protocol.js'));
for(const mode of [0,1,2,3,4]){const b=P.command(1,32,{controlMode:mode,controlSpeed:120,controlCruise:360}),v=new DataView(b.buffer);assert.equal(b[10],32);assert.equal(b[11],mode);assert.equal(v.getFloat32(22,true),120);assert.equal(v.getFloat32(26,true),360);}
for(const args of [{controlMode:5},{controlMode:2,controlSpeed:0},{controlMode:2,controlCruise:NaN},{controlMode:1,controlSpeed:1e300}])assert.throws(()=>P.command(1,32,args));
const p=new Uint8Array(48),v=new DataView(p.buffer);[1,1000,2,4,3,0].forEach((x,i)=>v.setUint32(i*4,x,true));v.setFloat32(24,120,true);v.setFloat32(28,360,true);v.setUint32(32,4000,true);const frames=[],parser=new P.Parser(f=>frames.push(f));const b=P.frame(39,1,p);parser.push(b.slice(0,13));parser.push(b.slice(13));assert.equal(frames.length,1);assert.equal(P.controlTelemetry(frames[0].payload).mode,2);assert.equal(P.controlTelemetry(frames[0].payload).wait,4000);assert.throws(()=>P.controlTelemetry(new Uint8Array(48)),/版本/);
console.log('PASS: control action32, modes/heartbeat, speed validation and fragmented versioned actual-mode telemetry');

v.setUint32(44,7,true);assert(P.controlTelemetry(p).routeSupported&&P.controlTelemetry(p).originalRoute);
