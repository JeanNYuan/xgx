const assert=require('assert/strict'),fs=require('fs'),vm=require('vm'),path=require('path');
const host=path.resolve(__dirname,'../../DebugHost');
function setup(){
 let now=0,serial=0,connected=true;const jobs=new Map(),sent=[],sentArgs=[];let next=0;
 const servo=(load=0)=>({id:7,loaded:load,mode:0,valid:27,age:0,loadAge:0,modeAge:0,voltageAge:0});
 const ctx={window:{},snapshot:{latched:false,motors:Array.from({length:6},()=>({online:true,flags:1,age:0})),dm:{online:true,state:0,age:0}},servoSnapshot:{items:[servo()]},dmZeroSnapshot:null,lastTelemetry:0,lastServoMs:0,performance:{now:()=>now},fresh:()=>connected,notify(){},log(){},servoControlReady:s=>!!s&&s.valid===27,servoFieldFresh:(s,bit,age)=>!!s&&age+now-ctx.lastServoMs<1500,setTimeout:(fn,ms)=>{jobs.set(++next,{at:now+ms,fn});return next;}};
 ctx.send=async(action,args)=>{sent.push(action);sentArgs.push({action,args});};vm.createContext(ctx);vm.runInContext(fs.readFileSync(path.join(host,'auto-enable.js'),'utf8'),ctx);
 async function flush(){for(let i=0;i<20;i++)await Promise.resolve();}
 async function advance(ms){const end=now+ms;for(;;){const due=[...jobs].filter(([,j])=>j.at<=end).sort((a,b)=>a[1].at-b[1].at)[0];if(!due)break;now=due[1].at;jobs.delete(due[0]);due[1].fn();await flush();}now=end;await flush();}
 return {ctx,api:ctx.window.XgxAutoEnable,sent,sentArgs,axis(address,flags,online=true){ctx.snapshot={...ctx.snapshot,motors:ctx.snapshot.motors.map((a,i)=>i===address-1?{...a,age:0,flags,online}:a)};ctx.lastTelemetry=now;},flush,advance,dm(state){ctx.snapshot={...ctx.snapshot,serial:++serial,dm:{online:true,age:0,state}};ctx.lastTelemetry=now;},servo(load,mode=0){const s=servo(load);s.mode=mode;ctx.servoSnapshot={items:[s]};ctx.lastServoMs=now;},disconnect(){connected=false;}};
}
(async()=>{
 let s=setup(),done=false;const action=s.api.prepare('dm').then(()=>{s.sent.push(6);done=true;});await s.flush();assert.deepEqual(s.sent,[5]);await s.advance(100);assert(!done,'ACK without enabled telemetry cannot move');s.dm(1);await s.advance(20);await action;assert.deepEqual(s.sent,[5,6]);await s.api.prepare('dm');assert.deepEqual(s.sent,[5,6],'already enabled does not send another enable');
 s=setup();let error='';const canceled=s.api.prepare('dm').catch(e=>{error=e.message});await s.flush();s.api.cancel();s.dm(1);await s.advance(20);await canceled;assert.match(error,/取消/);assert.deepEqual(s.sent,[5]);
 s=setup();const timeout=s.api.prepare('dm').catch(e=>e.message);await s.flush();await s.advance(2250);assert.match(await timeout,/超时/);assert.deepEqual(s.sent,[5]);
 s=setup();s.dm(8);await assert.rejects(s.api.prepare('dm'),/故障/);assert.equal(s.sent.length,0);s.dm(0);s.ctx.snapshot.latched=true;await assert.rejects(s.api.prepare('dm'),/锁存/);assert.equal(s.sent.length,0);
 s=setup();done=false;const turn=s.api.prepare('servo').then(()=>{s.sent.push(20);done=true;});await s.flush();assert.deepEqual(s.sent,[21]);await s.advance(100);assert(!done);s.servo(1);await s.advance(20);await turn;assert.deepEqual(s.sent,[21,20]);await s.api.prepare('servo');assert.deepEqual(s.sent,[21,20]);
 s=setup();s.servo(0,1);await assert.rejects(s.api.prepare('servo'),/位置模式/);assert.equal(s.sent.length,0);
 s=setup();const lost=s.api.prepare('servo').catch(e=>e.message);await s.flush();s.disconnect();await s.advance(20);assert.match(await lost,/断开/);assert.deepEqual(s.sent,[21]);
 s=setup();s.dm(1);s.servo(1);await s.api.group([{type:2},{type:3}],s.ctx.send,s.api.ticket());assert.deepEqual(s.sent,[11]);s=setup();await s.api.group([{type:4},{type:5}],s.ctx.send,s.api.ticket());assert.equal(s.sent.length,0,'unrelated groups must not enable devices');
 s=setup();const world=s.api.group([{type:6},{type:7,device:6}],s.ctx.send,s.api.ticket());await s.flush();assert.deepEqual(s.sent,[11,5]);s.dm(1);await s.advance(20);await world;assert.deepEqual(s.sent,[11,5]);
 s=setup();s.axis(5,0);s.axis(6,0);let gantryDone=false;const gantry=s.api.group([{type:1,device:5},{type:7,device:5},{type:7,device:6}],s.ctx.send,s.api.ticket()).then(()=>{gantryDone=true;});await s.flush();assert.deepEqual(s.sent,[11,1]);assert.equal(s.sentArgs[1].args.address,5);await s.advance(100);assert(!gantryDone,'enable ACK alone must not start group');s.axis(5,1);await s.advance(20);assert.deepEqual(s.sent,[11,1,1]);assert.equal(s.sentArgs[2].args.address,6);s.axis(6,1);await s.advance(20);await gantry;assert(gantryDone);
 s=setup();s.axis(5,0);s.axis(6,0,false);await assert.rejects(s.api.group([{type:1,device:5},{type:7,device:6}],s.ctx.send,s.api.ticket()),/6号.*无新反馈/);assert.equal(s.sent.length,0,'offline required axis preflight must not enable other axes');
 s=setup();s.axis(5,13);await assert.rejects(s.api.group([{type:1,device:5}],s.ctx.send,s.api.ticket()),/5号.*堵转/);assert.equal(s.sent.length,0);
 s=setup();s.axis(5,0);s.axis(6,0);const canceledAxes=s.api.group([{type:1,device:5},{type:1,device:6}],s.ctx.send,s.api.ticket()).catch(e=>e.message);await s.flush();s.api.cancel();s.axis(5,1);await s.advance(20);assert.match(await canceledAxes,/取消/);assert.deepEqual(s.sent,[11,1]);
 s=setup();await s.api.group([{type:1,device:5},{type:7,device:6}],s.ctx.send,s.api.ticket());assert.deepEqual(s.sent,[11],'enabled axes must not be enabled again');
 console.log('PASS: required gantry axes enable once, fresh feedback required, offline/stall/cancel guards;');
 console.log('PASS: enable-before-move, new feedback required, no duplicate enable, cancel/timeout/disconnect/latch/fault guards, servo position-mode guard, selective group preparation');
})().catch(e=>{console.error(e);process.exitCode=1});
