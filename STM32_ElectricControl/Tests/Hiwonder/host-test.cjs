const path=require("path"),host=path.resolve(__dirname,"../../DebugHost");
const fs=require('fs'),vm=require('vm'),assert=require('assert/strict');
const P=require(path.join(host,'protocol.js'));
const DeviceMonitor=require(path.join(host,'device-monitor.js'));
function setup(drop=()=>false){
 let now=0,next=0;const jobs=new Map(),nodes=new Map(),writes=[],applied=new Map();
 const node=id=>{if(!nodes.has(id))nodes.set(id,{id,value:({driveSpeed:'80',turnSpeed:'0.3',plotMotor:'0',plotSignal:'speed'})[id]??'0',dataset:{},classList:{toggle(){},add(){},remove(){}},children:/^motor[1-6]$/.test(id)?Array.from({length:9},()=>({})):[],options:[{},{},{}],selectedOptions:[{text:'speed'}],checkValidity:()=>true,appendChild(n){this.children.push(n)},addEventListener(){},getContext:()=>new Proxy({},{get:()=>()=>{}}),clientWidth:400,clientHeight:300});return nodes.get(id)};
 function timer(fn,delay,interval=0){const id=++next;jobs.set(id,{fn,at:now+delay,interval});return id}
 const context=vm.createContext({DebugDefaults:require(path.join(host,"debug-defaults.js")),RobotProtocol:P,DeviceMonitor,deviceStore:new DeviceMonitor.Store(),renderDeviceCards(){},paintFeedback(){},document:{getElementById:node,querySelectorAll:()=>[],createElement:()=>node('new'+(++next)),addEventListener(){}},window:{addEventListener(){},devicePixelRatio:1},navigator:{serial:{}},performance:{now:()=>now},crypto:{getRandomValues:x=>(x[0]=1,x)},Uint8Array,Uint32Array,DataView,Map,Date,Number,Math,Error,Blob,URL,setTimeout:(f,d)=>timer(f,d),clearTimeout:id=>jobs.delete(id),setInterval:(f,d)=>timer(f,d,d),clearInterval:id=>jobs.delete(id)});
 vm.runInContext(fs.readFileSync(path.join(host,'app.js'),'utf8')+`\n globalThis.api={send,act,driveStart,cancelDrive,received,parser,init(w){writer=w;snapshot=P.telemetry(new Uint8Array(292));snapshot.firmware=1;lastTelemetry=performance.now()},keepAlive(){lastTelemetry=performance.now()},count(){return pending.size},stale(){lastTelemetry=-10000}}`,context);
 vm.runInContext(fs.readFileSync(path.join(host,'auto-enable.js'),'utf8'),context);
 const api=context.api;
 api.init({async write(b){const bytes=Uint8Array.from(b),v=new DataView(bytes.buffer),seq=v.getUint32(4,true),action=bytes[10];writes.push({time:now,bytes,seq,action});if(!applied.has(seq))applied.set(seq,action);if(!drop(writes.at(-1),writes)){const payload=new Uint8Array(8);payload.set([action,1]);api.received({kind:17,seq,payload})}}});
 async function flush(){for(let i=0;i<40;i++)await Promise.resolve()}
 async function advance(delta){const end=now+delta;for(;;){const due=[...jobs].filter(([,j])=>j.at<=end).sort((a,b)=>a[1].at-b[1].at)[0];if(!due)break;now=due[1].at;api.keepAlive();if(due[1].interval)due[1].at+=due[1].interval;else jobs.delete(due[0]);await due[1].fn();await flush()}now=end;api.keepAlive();await flush()}
 return {api,writes,applied,advance,flush,button:dir=>Object.assign(node(dir),{dataset:{drive:dir}}),nodes};
}
(async()=>{
 let s=setup();await s.api.driveStart(s.button('left'));await s.flush();await s.advance(700);assert(s.writes.filter(x=>x.action===9).length>=7);assert.equal(s.api.count(),0);s.api.cancelDrive();await s.flush();const stopCount=s.writes.filter(x=>x.action===9).length;await s.advance(700);assert.equal(s.writes.filter(x=>x.action===9).length,stopCount);assert(s.writes.some(x=>x.action===10));
 s=setup((_,all)=>all.length===1);await s.api.driveStart(s.button('ccw'));await s.flush();await s.advance(160);assert.equal(s.writes[1].seq,s.writes[0].seq);assert.deepEqual(s.writes[1].bytes,s.writes[0].bytes);assert.equal(s.applied.size,1);await s.advance(140);assert(s.applied.size>=2);assert.equal(s.api.count(),0);s.api.cancelDrive();await s.flush();
 s=setup(x=>x.action===9);await s.api.driveStart(s.button('right'));await s.flush();await s.advance(50);s.api.cancelDrive();await s.flush();await s.advance(600);assert.equal(s.writes.filter(x=>x.action===9).length,1,'released velocity must never retry');assert.equal(s.api.count(),0);
 s=setup(x=>x.action===9);await s.api.driveStart(s.button('forward'));await s.flush();await s.advance(450);assert.equal(s.writes.length,3,'bounded retry count');assert.equal(s.api.count(),1,'no motion backlog');await s.advance(1600);assert(s.writes.some(x=>x.action===10));assert.equal(s.api.count(),0);
 s=setup(()=>true);const result=s.api.send(3,{pulses:160}).then(()=>false,()=>true);await s.flush();await s.advance(2100);assert.equal(await result,true);assert.equal(s.writes.length,1,'position command must stay single-shot');
 const frames=[],parser=new P.Parser(f=>frames.push(f));const payload=new Uint8Array(8);payload.set([9,1]);const frame=P.frame(17,42,payload);parser.push(new Uint8Array([165,90,1,99,0,0,0,0,255,0]));parser.push(frame.slice(0,7));parser.push(frame.slice(7));parser.push(frame);assert.equal(frames.length,2,'noise/fragment/merged ACK recovery');
 function config(s,value,version=2){const p=new Uint8Array(version===2?96:72),v=new DataView(p.buffer);v.setUint32(0,version,true);if(version===2)v.setFloat32(88,value,true);s.api.received({kind:33,payload:p});}
 s=setup();config(s,120);s.button('rampAccel').value='60';
 const apply=s.nodes.get('applyAccel').onclick();await s.flush();await apply;
 assert.deepEqual(s.writes.map(w=>w.action),[11,19],'stop/takeover before acceleration update');
 assert.equal(new DataView(s.writes[1].bytes.buffer).getFloat32(34,true),60,'acceleration must occupy motion config slot 4');
 assert.equal(s.nodes.get('applyAccel').disabled,true,'ACK alone is not readback confirmation');
 s.nodes.get('readAccel').onclick();assert.equal(s.nodes.get('rampAccel').value,'60','read cannot overwrite pending edit');
 config(s,120);assert.equal(s.nodes.get('applyAccel').disabled,true,'old device value is not success');
 await s.advance(10);config(s,60);assert.match(s.nodes.get('accelStatus').textContent,/已回读确认/);assert.equal(s.nodes.get('applyAccel').disabled,false);
 s.nodes.get('rampAccel').value='240';s.nodes.get('readAccel').onclick();assert.equal(s.nodes.get('rampAccel').value,'60');
 s.nodes.get('rampAccel').value='0';await s.nodes.get('applyAccel').onclick();assert.equal(s.writes.length,2,'reject unsafe acceleration before sending');
 config(s,120,1);s.nodes.get('rampAccel').value='60';await s.nodes.get('applyAccel').onclick();assert.equal(s.writes.length,2,'old config cannot verify new setting');
 s=setup(w=>w.action===19);config(s,120);s.button('rampAccel').value='240';const timeout=s.nodes.get('applyAccel').onclick();await s.flush();await s.advance(2100);await timeout;assert.match(s.nodes.get('accelStatus').textContent,/未应用成功/);assert.equal(s.nodes.get('applyAccel').disabled,false);
 s=setup();config(s,120);s.button('rampAccel').value='240';await s.nodes.get('applyAccel').onclick();await s.advance(2100);assert.match(s.nodes.get('accelStatus').textContent,/尚未确认/,'missing readback must not claim success');
 s=setup();s.button('turnSpeed').value='20';await s.api.driveStart(s.button('ccw'));await s.flush();
 assert.equal(new DataView(s.writes.at(-1).bytes.buffer).getFloat32(38,true),20,'20 rad/s must be sent unchanged');s.api.cancelDrive();await s.flush();
 s=setup();s.button('driveSpeed').value='2000';await s.api.driveStart(s.button('forward'));await s.flush();assert.equal(new DataView(s.writes.at(-1).bytes.buffer).getFloat32(30,true),2000);s.api.cancelDrive();await s.flush();
 assert.equal(new DataView(P.command(1,6,{position:-2,velocity:50}).buffer).getFloat32(26,true),50);
 assert.throws(()=>P.command(1,9,{omega:1e300}),/32位/,'reject float32 overflow');
 assert.throws(()=>P.command(1,18,{rpm:3001}),/超出范围/,'Emm 3000 RPM is a protocol boundary');
 s=setup(w=>w.action===9);s.button('turnSpeed').value='50';await s.api.driveStart(s.button('ccw'));await s.flush();
 const rejected=s.writes.at(-1),rejection=new Uint8Array(8);rejection[0]=9;new DataView(rejection.buffer).setInt8(1,-6);s.api.received({kind:17,seq:rejected.seq,payload:rejection});await s.flush();
 assert.match(s.nodes.get('notice').textContent,/3000 RPM/,'stop ACK must not erase the rejection reason');assert(s.writes.some(w=>w.action===10));await s.advance(400);assert.equal(s.writes.filter(w=>w.action===9).length,1,'rejected motion must not keep sending');
 const html=fs.readFileSync(path.join(host,'index.html'),'utf8');for(const id of ['driveSpeed','turnSpeed','dmSpeed']){const tag=html.match(new RegExp('<input id="'+id+'"[^>]*>'))[0];assert(!/\smax=/.test(tag),id+' must not have an upper tuning limit');}
 function servoFrame(voltage=7400,mode=0,load=1){const p=new Uint8Array(168),v=new DataView(p.buffer);v.setUint32(0,1,true);for(let n=0;n<2;n++){const o=8+80*n;for(const [at,value] of [[0,n+7],[4,1],[12,n?250:500],[16,voltage],[20,32],[24,load],[28,mode],[32,31],[36,2]])v.setUint32(o+at,value,true);}return P.frame(34,1,p);}
 s=setup();assert.equal(s.nodes.get('servoMove').disabled,true,'old firmware cannot enable servo controls');s.button('servoId').value='7';
 const packet=servoFrame();s.api.parser.push(packet.slice(0,7));s.api.parser.push(packet.slice(7));assert.equal(s.nodes.get('servoMove').disabled,false);assert.match(s.nodes.get('servo7Position').textContent,/120.00/);
 s.button('servoAngle').value='120';s.button('servoTime').value='1000';s.nodes.get('servoMove').onclick();await s.flush();assert.deepEqual(s.writes.map(w=>w.action),[11,20]);
 const move=s.writes.at(-1).bytes;assert.equal(move[11],7);assert.equal(new DataView(move.buffer).getUint16(12,true),1000);assert.equal(new DataView(move.buffer).getUint32(18,true),500);
 s.nodes.get('servoId').value='7';s.nodes.get('servoId').onchange();s.nodes.get('servoCopy').onclick();assert.equal(s.nodes.get('servoAngle').value,'120.00');
 s.nodes.get('servoPlus').onclick();await s.flush();assert.equal(s.writes.at(-1).bytes[11],7);assert.equal(new DataView(s.writes.at(-1).bytes.buffer).getUint32(18,true),521);
 const count=s.writes.filter(w=>w.action===20).length;await s.advance(600);assert.equal(s.writes.filter(w=>w.action===20).length,count,'servo movement must not repeat');
 s.api.parser.push(servoFrame(11830));assert.match(s.nodes.get('servoVoltageWarning').textContent,/11.83 V/,'show the actual out-of-spec feedback');assert.equal(s.nodes.get('servoEnable').disabled,false,'voltage warning is not a second host voltage cutoff');assert.equal(s.nodes.get('servoMove').disabled,false);assert.equal(s.nodes.get('servoUnload').disabled,false);
 s.api.parser.push(servoFrame(7400,0,0));assert.match(s.nodes.get('servoControlStatus').textContent,/当前卸力/);assert.equal(s.nodes.get('servoEnable').disabled,false);assert.equal(s.nodes.get('servoMove').disabled,false,'unloaded positional servo can auto-enable before moving');
 s.api.parser.push(servoFrame(7400,1));assert(s.nodes.get('servoMove').disabled);assert.equal(s.nodes.get('servoMode').disabled,false);
 s.api.parser.push(servoFrame());await s.advance(1600);assert(s.nodes.get('servoMove').disabled&&s.nodes.get('servoCopy').disabled,'stale servo fields cannot be used');
 assert.throws(()=>P.command(1,20,{address:7,servoPosition:1001,durationMs:1000}),/舵机位置/);assert.throws(()=>P.command(1,20,{address:5,servoPosition:500,durationMs:1000}),/舵机ID/);
 assert.throws(()=>P.command(1,20,{address:8,servoPosition:500,durationMs:1000}),/舵机ID/);
 const grip=P.command(3,29,{gripOp:2,pulseUs:1500,durationMs:600});assert.equal(grip[10],29);assert.equal(grip[11],2);assert.equal(new DataView(grip.buffer).getUint32(18,true),1500);assert.equal(new DataView(grip.buffer).getUint32(22,true),600);
 s=setup();s.api.stale();await s.api.act(8);assert(s.writes.some(w=>w.action===8),'emergency stop remains available with stale telemetry');
 console.log('PASS: ID7 servo parsing/jog/time, retired ID8 rejected, SG90 action29 wire fields; existing motion/ACK/acceleration/parser regression');
})().catch(e=>{console.error(e);process.exitCode=1});
