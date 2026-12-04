
const fs=require('fs'),path=require('path'),vm=require('vm'),assert=require('assert');
const root=path.resolve(__dirname,'../..'),M=require(path.join(root,'DebugHost/mission-protocol.js'));
const nodes=new Map(),timers=[];let time=1000,lastBlob=null;
class Element{
 constructor(){this.disabled=false;this.style={};this.parentElement={insertBefore(){}};this._text='';}
 set textContent(v){this._text=String(v);}get textContent(){return this._text;}
 set innerHTML(s){for(const m of s.matchAll(/id="([^"]+)"/g))get(m[1]);}
 getContext(){return null;}scrollIntoView(){}click(){}
}
function get(id){if(!nodes.has(id))nodes.set(id,new Element());return nodes.get(id);}
const c={MissionProtocol:M,document:{createElement:()=>new Element(),getElementById:get,querySelector:()=>new Element()},performance:{now:()=>time},writer:{},fresh:()=>true,location:{hash:'#vision-data'},setInterval:fn=>timers.push(fn),setTimeout(){},Date,Math,JSON,Blob:class{constructor(parts){this.text=parts.join('');lastBlob=this;}},URL:{createObjectURL:()=>"blob:test",revokeObjectURL(){}}};c.window=c;
vm.createContext(c);vm.runInContext(fs.readFileSync(path.join(root,'DebugHost/vision-monitor.js'),'utf8'),c);
const names=['state','mode','rings','ringSeq','phase','group','step','fault','profileMask','profileHash','slotA','slotB','held','target','runId','events','duplicates','started','lineFrames','lineAge','blockFrames','blockAge','dx','dy','deg','aligned','blockState','blockColor','blockPhase','grabEvents','groupCount','waitingConfirm'];
function frame(o){const p=new Uint8Array(160),v=new DataView(p.buffer);v.setUint32(0,1,true);v.setUint32(4,o.time,true);for(const [i,k]of names.entries())v.setInt32(8+4*i,o[k]||0,true);return p;}
c.XgxVisionMonitor.base({firmware:3,line:{error:-12,steer:8}});
c.XgxVisionMonitor.receive(frame({time:10000,lineFrames:90,lineAge:20,blockFrames:100,blockAge:10,dx:-30,dy:14,deg:-600,blockColor:82,blockState:1,blockPhase:2}));
assert.strictEqual(get('vmDx').textContent,'-30');assert.strictEqual(get('vmDy').textContent,'14');assert.strictEqual(get('vmAngle').textContent,'-6.00');assert(get('vmLink').textContent.includes('有目标'));assert.strictEqual(get('vmLineError').textContent,'-12');
time+=200;c.XgxVisionMonitor.receive(frame({time:10200,lineFrames:100,lineAge:20,blockFrames:110,blockAge:10,blockColor:63,blockState:8,blockPhase:2}));
assert(get('vmLink').textContent.includes('当前无目标'));assert(get('vmValidity').textContent.includes('丢失占位'));assert.strictEqual(get('vmRate').textContent,'50.0 fps');
time+=600;timers[0]();assert(get('vmLink').textContent.includes('断流'));
get('vmPause').onclick();time+=100;c.XgxVisionMonitor.receive(frame({time:10900,blockFrames:120,blockAge:0,dx:8,dy:-2,blockColor:66,blockState:1,blockPhase:4}));assert.strictEqual(get('vmDx').textContent,'8');assert(get('vmColor').textContent.includes('圆环'));
get('vmExport').onclick();assert(lastBlob.text.includes('utc,mcu_ms,phase,color,dx,dy'));assert.strictEqual(lastBlob.text.split('\r\n').length,3);
c.XgxVisionMonitor.reset();assert.strictEqual(get('vmDx').textContent,'—');
c.writer=null;timers[0]();assert.strictEqual(get('vmLink').textContent,'串口未连接');
console.log('PASS: existing telemetry decoded, signed dx/dy/angle, count-based FPS, loss distinguished from stale, pause keeps live values, CSV and disconnect reset; no send API needed');

// Both cameras update independently; stale target data cannot hide live line data.
c.writer={};get("vmPause").onclick();time+=200;
const line=new Uint8Array(80),lv=new DataView(line.buffer);lv.setUint32(0,1,true);lv.setUint32(4,12000,true);
[7,-23,250,111,20,42,2,3,9999,4,0,0,7,123,0].forEach((v,i)=>lv.setInt32(8+4*i,v,true));
c.XgxVisionMonitor.receiveLine(line);
assert.strictEqual(get('vmLineError').textContent,'-23');assert.strictEqual(get('vmLineLink').textContent,'数据在线');assert(get('vmLineValidity').textContent.includes('丢线'));assert.strictEqual(get('vmLineFlags').textContent,'42 / 0x2');
get('vmLineExport').onclick();assert(lastBlob.text.includes('utc,time,state,error,steer,frames'));
time+=600;timers[0]();assert.strictEqual(get('vmLineLink').textContent,'数据超时');
console.log('PASS: independent line packet, signed pixel error, flags, loss versus stale, own CSV');
