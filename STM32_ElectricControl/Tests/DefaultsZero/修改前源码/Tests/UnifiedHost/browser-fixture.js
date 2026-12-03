window.addEventListener("error",event=>document.body.dataset.testError=event.message);
(async()=>{
 const check=(ok,message)=>{if(!ok)throw Error(message);};
 const sleep=ms=>new Promise(r=>setTimeout(r,ms));
 async function until(fn){const end=performance.now()+2500;while(!fn()){if(performance.now()>end)throw Error("Browser condition timed out");await sleep(15);}}
 const groups=new Map(),writes=[];let vision=false,latched=false,queried=0,gripEnabled=0,gripPulse=2000;
 const status={state:0,mode:0,group:0,step:0,groupCount:0,runId:0,features:3};
 const keys=["state","mode","rings","ringSeq","phase","group","step","fault","profileMask","profileHash","slotA","slotB","held","target","runId","events","duplicates","started","lineFrames","lineAge","blockFrames","blockAge","dx","dy","deg","aligned","blockState","blockColor","blockPhase","grabEvents","groupCount","waitingConfirm"];
 function groupHash(group){let h=Math.imul(2166136261^group.count,16777619)>>>0;for(const raw of group.steps)for(const b of raw)h=Math.imul(h^b,16777619)>>>0;return h;}
 function feed(){
  const p=new Uint8Array(292),v=new DataView(p.buffer);v.setUint32(0,30000,true);v.setUint32(4,3,true);v.setUint32(8,(vision?1:0)|(latched?256:0),true);
  for(let i=0;i<6;i++){const o=32+i*32;v.setUint32(o,1,true);v.setUint32(o+4,20,true);v.setFloat32(o+8,18,true);v.setUint32(o+20,1,true);}v.setUint32(224,1,true);v.setUint32(232,1,true);v.setFloat32(240,.25,true);serialChunk(P.frame(32,0,p));
  const servo=new Uint8Array(168),s=new DataView(servo.buffer);s.setUint32(0,1,true);for(let i=0;i<2;i++){const o=8+i*80;for(const [at,val]of [[0,7+i],[4,1],[12,125],[16,7400],[20,30],[24,1],[32,31]])s.setUint32(o+at,val,true);}serialChunk(P.frame(34,0,servo));
  const packet=new Uint8Array(160),m=new DataView(packet.buffer);m.setUint32(0,1,true);m.setUint32(4,30000,true);status.profileMask=[...groups].reduce((bits,[i,g])=>bits|(g.ready?1<<i:0),0);keys.forEach((key,i)=>m.setUint32(8+i*4,status[key]??0,true));m.setFloat32(136,80,true);m.setUint32(144,3,true);m.setUint32(148,queried,true);m.setUint32(152,groups.get(queried)?.ready?groupHash(groups.get(queried)):0,true);serialChunk(P.frame(35,0,packet));
  const grip=new Uint8Array(64),g=new DataView(grip.buffer);[1,30000,1,gripEnabled,gripPulse,gripPulse,800,2000,0,0,0,0,0,0,0,50].forEach((x,i)=>g.setUint32(4*i,x,true));serialChunk(P.frame(36,0,grip));
 }
 writer={async write(bytes){
  const p=bytes.slice(10,42),v=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength);writes.push(p);
  if(p[0]===27){const gi=p[1];if(p[3]===0)groups.set(gi,{count:new DataView(p.buffer).getUint32(24,true),steps:[],ready:false});else if(p[3]===255){check(groups.get(gi).steps.length===groups.get(gi).count,"Group sealed before all steps");groups.get(gi).ready=true;queried=gi;}else groups.get(gi).steps[p[2]]=p;}
  if(p[0]===26){if(p[1]===10){check(new DataView(p.buffer).getFloat32(8,true)===80,"Wrong independent line speed");vision=true;status.state=0;status.mode=0;}if(p[1]===0){vision=false;status.state=8;}if(p[1]===11)queried=p[2];if(p[1]===6||p[1]===7){vision=false;status.mode=p[1]===6?2:1;status.state=9;status.group=p[2];status.step=p[4]?p[5]:0;status.groupCount=p[4]?p[5]+1:groups.get(p[2]).count;status.runId++;}}
  if(p[0]===29){gripEnabled=p[1]===4?0:1;gripPulse=p[1]===2?800:p[1]===3?2000:new DataView(p.buffer).getUint32(8,true)||gripPulse;}
  if(p[0]===8){latched=true;vision=false;status.state=7;status.fault=1;}if(p[0]===11){vision=false;status.state=8;}
  const ack=new Uint8Array(8);ack.set([p[0],1]);queueMicrotask(()=>{serialChunk(P.frame(17,v.getUint32(4,true),ack));feed();});
 }};port={};feed();const refresher=setInterval(feed,100);
 check(document.querySelectorAll("#connect").length===1,"More than one serial connection UI");
 check(!document.querySelector('iframe'),"Controls must use one shared transport, not iframe apps");
 check(!document.getElementById("nextRing")&&!document.getElementById("runMode"),"Ring workflow still required by default");
 document.querySelector('[data-view="groupsView"]').click();check(!document.getElementById("groupsView").hidden,"Group view missing");
 check(document.getElementById("agSelect").options.length===4,"Expected four independent starter groups");
 document.getElementById("agName").value="我的第一套动作";document.getElementById("agName").dispatchEvent(new Event('change'));check(document.getElementById("agSelect").value==="0"&&document.getElementById("agSelect").selectedOptions[0].textContent.includes("动作组1 · 我的第一套动作"),"Rename changed group identity");
 document.getElementById("agLineStart").click();await until(()=>vision);check(writes.some(p=>p[0]===26&&p[1]===10),"Line start did not use shared connection");
 await until(()=>!document.getElementById("agAddStep").disabled);document.getElementById("agAddStep").click();const type=document.querySelector('.group-step-head select');type.value=3;type.dispatchEvent(new Event('change'));
 document.querySelector('.group-step .actions button').click();const draft=JSON.parse(localStorage.getItem('xgx-actions-v2'));check(draft.groups[0].steps[0].target===30,"Teach current servo angle failed");
 document.getElementById("agRun").click();await until(()=>status.state===9);check(!vision,"Group did not pause line following");check(document.getElementById("moveDm").disabled,"Manual controls compete with running group");
 check([...groups.keys()].length===1&&groups.has(0),"Unconfigured unrelated groups must not be required or uploaded");
 await sleep(650);check(writes.some(p=>p[0]===26&&p[1]===4),"Group heartbeat missing");
 status.state=6;feed();await sleep(40);check(!vision,"Group completion auto-resumed line unexpectedly");check(writes.filter(p=>p[0]===26&&p[1]===10).length===1,"Unexpected auto-start command");
 document.getElementById("agLineStart").click();await until(()=>vision);document.getElementById("agLinePause").click();await until(()=>!vision);await sleep(30);
 const runs=writes.filter(p=>p[0]===26&&p[1]===6).length;document.getElementById("agRun").click();document.getElementById("agStop").click();await sleep(120);check(writes.filter(p=>p[0]===26&&p[1]===6).length===runs,"Stop did not cancel upload-to-run chain");
 await sleep(50);document.getElementById("agApply").click();await until(()=>document.getElementById("agApplied").textContent.includes("一致"));
 check(!writes.some(p=>p[0]===28||p[0]===26&&[1,2,3,8].includes(p[1])),"Simple group UI started/reset complete ring workflow");
 document.querySelector('[data-view="manualView"]').click();document.querySelector('[data-tab="gripper"]').click();document.getElementById("gripClose").click();await until(()=>gripEnabled&&gripPulse===800&&!actionBusy);check(document.getElementById("gripPulseRead").textContent.includes("800"),"SG90 readback missing");document.getElementById("gripOpen").click();await until(()=>gripPulse===2000&&!actionBusy);
 check(!DeviceMonitor.devices.some(d=>d.id==="servo8")&&DeviceMonitor.devices.some(d=>d.id==="gripper"),"Retired servo8 still presented as feedback device");
 document.querySelector('[data-view="groupsView"]').click();await until(()=>!document.getElementById("agAddStep").disabled);document.getElementById("agAddStep").click();const last=document.querySelectorAll('.group-step-head select');last[last.length-1].value=5;last[last.length-1].dispatchEvent(new Event('change'));document.getElementById("agApply").click();await until(()=>document.getElementById("agApplied").textContent.includes("一致"));check(groups.get(0).steps.some(p=>p[3]===5&&new DataView(p.buffer).getUint32(8,true)===800),"SG90 action group pulse/unit mismatch");
 document.querySelector('[data-view="manualView"]').click();document.querySelector('[data-tab="gripper"]').click();
 document.querySelector('[data-view="groupsView"]').click();
 notify("模拟反馈预览 · 已验证单连接、示教、单组下发、暂停运行和手动恢复");document.body.dataset.browserChecks="passed";document.body.dataset.layoutWidth=document.documentElement.scrollWidth+"/"+innerWidth;
 window.__mock={status,writes,feed,refresher};
})().catch(error=>{document.body.dataset.testError=error.stack||error.message;document.body.appendChild(document.createTextNode(error.stack));});


