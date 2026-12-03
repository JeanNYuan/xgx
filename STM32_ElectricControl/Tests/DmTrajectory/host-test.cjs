const assert=require('assert/strict'),fs=require('fs'),vm=require('vm'),path=require('path');
const host=path.resolve(__dirname,'../../DebugHost'),P=require(path.join(host,'protocol.js')),Monitor=require(path.join(host,'device-monitor.js'));
function setup(){
 let now=0,rev=1,value=2,state=0;const nodes=new Map(),jobs=new Map(),writes=[];let next=0;
 const node=id=>{if(!nodes.has(id))nodes.set(id,{value:'2',disabled:false,textContent:''});return nodes.get(id)};
 const ctx={window:{},document:{getElementById:node},performance:{now:()=>now},Math,Number,Error,actionBusy:false,snapshot:{latched:false,dm:{online:true,state:1,speed:0}},dmZeroSnapshot:null,dmMotionSnapshot:null,lastDmMotionMs:0,fresh:()=>true,number:id=>Number(node(id).value),text:(id,s)=>node(id).textContent=s,notify(){},setTimeout:(fn)=>{jobs.set(++next,fn);return next},clearTimeout:id=>jobs.delete(id)};
 ctx.act=async(action,args)=>{writes.push({action,args});return true};ctx.refreshButtons=()=>ctx.window.XgxDmMotion?.render();
 vm.createContext(ctx);vm.runInContext(fs.readFileSync(path.join(host,'dm-motion.js'),'utf8'),ctx);
 const feed=(a=value,r=rev,s=state)=>{value=a;rev=r;state=s;ctx.dmMotionSnapshot={acceleration:a,revision:r,state:s,position:0,velocity:0,remaining:0};ctx.lastDmMotionMs=now;ctx.window.XgxDmMotion.receive();};
 return {ctx,node,writes,feed,jobs,advance(dt){now+=dt;ctx.window.XgxDmMotion.render();}};
}
(async()=>{
 const wire=P.command(20,31,{acceleration:3});assert.equal(wire[10],31);assert.equal(new DataView(wire.buffer).getFloat32(22,true),3);
 for(const a of [NaN,Infinity,0,-1,.001,1001])assert.throws(()=>P.command(1,31,{acceleration:a}),/加速度/);
 const payload=new Uint8Array(48),v=new DataView(payload.buffer);[1,500,2,1].forEach((x,i)=>v.setUint32(4*i,x,true));[3,.5,-.4,2,10,1.2].forEach((x,i)=>v.setFloat32(16+4*i,x,true));const frames=[],parser=new P.Parser(f=>frames.push(f));const packet=P.frame(38,1,payload);parser.push(packet.slice(0,9));parser.push(packet.slice(9));assert.equal(frames.length,1);const decoded=P.dmMotionTelemetry(frames[0].payload);assert.equal(decoded.acceleration,3);assert(Math.abs(decoded.velocity+.4)<1e-6);assert.throws(()=>P.dmMotionTelemetry(new Uint8Array(48)),/版本/);
 let s=setup();assert(s.node('applyDmAccel').disabled&&s.node('moveDm').disabled);s.feed();s.node('dmAccel').value='3';await s.node('applyDmAccel').onclick();assert.deepEqual(s.writes.map(w=>w.action),[31]);assert(s.node('applyDmAccel').disabled,'ACK alone cannot confirm new device value');s.feed(2,1);assert(s.node('applyDmAccel').disabled);s.feed(2,2);assert(s.node('applyDmAccel').disabled);s.feed(3,3);assert.match(s.node('dmAccelStatus').textContent,/已回读确认/);assert(!s.node('applyDmAccel').disabled);
 s.node('dmAccel').value='4';s.feed();assert.equal(s.node('dmAccel').value,'4');s.node('readDmAccel').onclick();assert.equal(s.node('dmAccel').value,'3');s.feed(3,3,1);assert(s.node('applyDmAccel').disabled);await s.node('applyDmAccel').onclick();assert.equal(s.writes.length,1);s.feed(3,3,2);s.advance(1300);assert(s.node('applyDmAccel').disabled);s.ctx.window.XgxDmMotion.reset();
 s=setup();s.feed();s.node('dmAccel').value='5';await s.node('applyDmAccel').onclick();for(const fn of [...s.jobs.values()])fn();assert.match(s.node('dmAccelStatus').textContent,/尚未确认/);assert(!s.node('applyDmAccel').disabled);s.node('dmAccel').value='0';await s.node('applyDmAccel').onclick();assert.equal(s.writes.length,1);
 s=setup();s.feed(Math.fround(.01),4,0);s.node('readDmAccel').onclick();assert.equal(s.node('dmAccel').value,'0.01','float32 readback must remain within the HTML minimum');
 const store=new Monitor.Store(),base={time:500,motors:[],dm:{online:true,age:0,state:1,position:0,speed:0,torque:0}};store.dmMotion(decoded,0);store.telemetry(base,0);assert(Math.abs(store.view('dm',10).values.commandSpeed+.4)<1e-6);assert(store.csv().includes('trajectory_reference'));store.telemetry(base,1300);assert.equal(store.view('dm',1300).values.commandSpeed,undefined,'stale planned values must not look current');store.clear();assert.equal(store.motion,null);
 console.log('PASS: action31, fragmented profile telemetry, ACK versus revised RAM readback, edits, stale/active guards, timeout, reference curves and CSV provenance');
})().catch(e=>{console.error(e);process.exitCode=1});
