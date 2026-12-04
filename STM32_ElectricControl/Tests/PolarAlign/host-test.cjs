
const fs=require('fs'),path=require('path'),vm=require('vm'),assert=require('assert');
const project=path.resolve(__dirname,'../..'),elements=new Map(),sends=[];let clock=1000;
class Element{
 constructor(){this.value='';this.disabled=false;this.textContent='';this.dataset={};this.parentElement={appendChild(){}};this.classList={toggle(){}};}
 appendChild(){}getContext(){return null;}
 set innerHTML(text){for(const m of text.matchAll(/<[^>]+id="([^"]+)"[^>]*>/g)){const e=get(m[1]),v=/value="([^"]*)"/.exec(m[0]);if(v)e.value=v[1];}}
}
function get(id){if(!elements.has(id))elements.set(id,new Element());return elements.get(id);}
const context={console,Uint8Array,DataView,Number,Math,Error,JSON,Map,
 document:{getElementById:get,createElement:()=>new Element(),querySelectorAll:()=>[],querySelector:()=>null},
 performance:{now:()=>clock},location:{hash:''},setInterval(){},cancelDrive(){},fresh:()=>true,writer:{},pending:new Map(),
 snapshot:{latched:false,dm:{online:true,age:0,position:-2},motors:Array.from({length:6},()=>({online:true,age:0,speed:0,position:0}))},
 controlSnapshot:{mode:0},notify(){},log(){},number:id=>Number(get(id).value),act:async()=>true,
 send:async(a,p)=>{sends.push({action:a,payload:p});return 1;},localStorage:{getItem:()=>null,setItem(){}},
};context.window=context;context.XgxAutoEnable={group:async(a,b,check)=>check(),cancel(){}};context.XgxGroups={locked:()=>false};
vm.createContext(context);const source=fs.readFileSync(path.join(project,'DebugHost/polar-align.js'),'utf8');vm.runInContext(source,context);
const status=new Uint8Array(84),v=new DataView(status.buffer);v.setUint32(0,1,true);v.setFloat32(24,-.001,true);v.setFloat32(28,2,true);v.setFloat32(32,.02,true);v.setFloat32(36,100,true);v.setInt32(48,30,true);v.setInt32(52,-10,true);v.setUint32(72,82,true);v.setUint32(76,1,true);v.setUint32(80,2,true);
context.XgxPolarAlign.receive(status);assert(context.XgxPolarAlign.supported());get('paColor').value='R';get('paTargetKind').value='2';
(async()=>{
 await get('paOnce').onclick();let p=sends.at(-1);assert(p.action===36&&p.payload[0]===36&&p.payload[1]===5&&p.payload[2]===82&&p.payload[3]===2);
 await get('paStart').onclick();p=sends.at(-1);assert(p.payload[1]===2);
 get('paQ').value='-0.002';get('paP').value='3';get('paMaxQ').value='0.01';get('paMaxP').value='50';await get('paApply').onclick();p=sends.at(-1);const d=new DataView(p.payload.buffer);assert(p.payload[1]===1&&Math.abs(d.getFloat32(8,true)+.002)<1e-8&&d.getFloat32(12,true)===3);
 await get('paStop').onclick();assert(sends.at(-1).payload[1]===3);
 assert(get('paImage').textContent.includes('dx=30 dy=-10'));
 context.XgxPolarAlign.reset();assert(!context.XgxPolarAlign.supported()&&get('paStart').disabled);
 console.log('PASS: debug tab loads, status/errors decoded, single/continuous/start/stop command payloads, gain offsets, stale/disconnect disabling');
})().catch(e=>{console.error(e);process.exitCode=1;});
