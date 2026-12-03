"use strict";
const $=id=>document.getElementById(id),P=RobotProtocol,M=MissionProtocol;
const store=new DeviceMonitor.Store(),pending=new Map(),logs=[];
let port=null,reader=null,writer=null,readTask=null,closing=false,busy=false,seq=crypto.getRandomValues(new Uint32Array(1))[0];
let base=null,servo=null,status=null,baseAt=0,statusAt=0,servoAt=0,lastDeviceTime=null,crcCount=0,rxCount=0;
let lastBeat=0,lastInput=0,ringId=0,lastRingId=null,lastPhase=null,lastStateKey="",selectedStep=0;
let currentJob=null;
let profile=M.defaults();
try{const saved=localStorage.getItem("xgx-mission-profile-v1");if(saved)profile=M.validateProfile(JSON.parse(saved));}catch(e){console.warn(e);}
const char=value=>[82,71,66].includes(value)?String.fromCharCode(value):"空";
const active=()=>status&&[1,2,3,4,5,9].includes(status.state);
const fresh=()=>!!writer&&!!base&&!!status&&performance.now()-baseAt<1200&&performance.now()-statusAt<1200;
function text(id,value){$(id).textContent=value;}
function notice(message,error=false){text("notice",message);$("notice").classList.toggle("error",error);}
function log(message){logs.push(new Date().toLocaleTimeString()+"  "+message);if(logs.length>500)logs.shift();text("log",logs.join("\n"));$("log").scrollTop=$("log").scrollHeight;}
function num(id){const el=$(id);if(!el.checkValidity()||el.value.trim()==="")throw Error("请检查 "+id);return Number(el.value);}
function localHash(){try{return M.hash(profile);}catch{return null;}}
function matched(){const hash=localHash();return hash!==null&&status?.profileMask===4095&&status.profileHash===hash;}
function profileReady(){return profile.groups.every((g,i)=>g.reviewed&&(i%2===0||g.steps.some(s=>[1,2,3].includes(s.type))));}
function failure(code){return ({"-1":"命令参数无效","-2":"机构命令队列忙","-3":"全部失能锁存","-7":"舵机反馈过期","-9":"舵机未使能或未处于位置模式","-21":"动作组未完整下发或校验不符","-22":"当前阶段/输入来源不接受此操作","-23":"机构未就绪：检查在线、使能、位置模式及堵转状态","-24":"未确认允许实物执行","-30":"任务运行或停止中，请先停止任务","-8":"旧固件的电压门槛拦截"})[code]??"固件拒绝，状态码 "+code;}
function payload(action,args){return action<=25?P.command(0,action,args).slice(10,42):args;}
async function send(action,args={},urgent=false){
 if(!writer)throw Error("串口尚未连接");
 if(!urgent&&pending.size)throw Error("上一条指令正在等待应答");
 const id=seq=(seq+1)>>>0,bytes=P.frame(16,id,payload(action,args)),started=performance.now();
 const ack=new Promise((resolve,reject)=>{const timer=setTimeout(()=>{pending.delete(id);reject(Error("应答超时；不要重复点击位置命令，先检查设备反馈"));},2000);pending.set(id,{resolve,reject,timer,action,started});});ack.catch(()=>{});
 try{await writer.write(bytes);}catch(e){const item=pending.get(id);if(item){clearTimeout(item.timer);pending.delete(id);item.reject(e);}}
 return ack;
}
async function waitIdle(){const start=performance.now();while(pending.size){if(performance.now()-start>2200)throw Error("串口忙，请查看通信记录");await new Promise(r=>setTimeout(r,10));}}
function checkCancelled(){if(currentJob?.cancelled)throw Error("操作已取消");}
async function transact(action,args={}){checkCancelled();await waitIdle();checkCancelled();const result=await send(action,args);checkCancelled();return result;}
async function task(fn){if(busy)return;const job={cancelled:false};currentJob=job;busy=true;render();try{await fn();}catch(e){if(!job.cancelled){notice(e.message,true);log(e.message);}}finally{if(currentJob===job)currentJob=null;busy=false;render();}}
function cancelJob(){if(currentJob)currentJob.cancelled=true;}
async function stopNow(emergency=false){cancelJob();try{await send(emergency?8:26,emergency?{}:M.control(0),true);notice(emergency?"已请求全部失能锁存，KEY0等效；复位后恢复控制":"停止请求已接受：底盘停车，机构停止并保留力矩；查看实物与反馈确认",emergency);}catch(e){notice(e.message,true);log(e.message);}}
function rejectAll(message){for(const item of pending.values()){clearTimeout(item.timer);item.reject(Error(message));}pending.clear();}
function received(frame){
 try{
  if(frame.kind===17){const item=pending.get(frame.seq);if(!item)return;const v=new DataView(frame.payload.buffer,frame.payload.byteOffset);if(frame.payload[0]!==item.action)return;clearTimeout(item.timer);pending.delete(frame.seq);text("ackTime","应答："+Math.round(performance.now()-item.started)+" ms");const result=v.getInt8(1);if(result===1)item.resolve();else item.reject(Error(failure(result)));return;}
  if(frame.kind===32){const next=P.telemetry(frame.payload);if(lastDeviceTime!==null&&next.time<lastDeviceTime&&lastDeviceTime-next.time<0xf0000000){rejectAll("F407已复位");status=null;servo=null;store.clear();lastStateKey="";notice("设备已复位，任务不会自动恢复；动作组在RAM中，需要重新下发",true);log("F407复位：清除当前会话状态");}lastDeviceTime=next.time;base=next;baseAt=performance.now();store.telemetry(next,baseAt);}
  if(frame.kind===34){servo=P.servoTelemetry(frame.payload);servoAt=performance.now();store.servos(servo,servoAt);}
  if(frame.kind===35){status=M.telemetry(frame.payload);statusAt=performance.now();
   const key=[status.runId,status.state,status.phase,status.group,status.step,status.fault].join("/");
   if(key!==lastStateKey){lastStateKey=key;log(M.stateNames[status.state]+" · 阶段 "+status.phase+" · "+(M.groupNames[status.group]??"—")+" · 步骤 "+(status.step+1)+(status.fault?" · "+M.faults[status.fault]:""));}
   if(lastPhase!==status.phase){lastPhase=status.phase;if(status.phase){$("simColor").value=status.phase<=3?$("pickOrder").value[status.phase-1]:char(status.target);offsetTarget();}}
  }
  render();
 }catch(e){notice(e.message,true);log(e.message);}
}
const parser=new P.Parser(received,error=>{crcCount++;text("crcCount","CRC错误："+crcCount);log(error);});
async function connect(){
 if(port||busy)return;busy=true;render();
 try{
  if(!navigator.serial)throw Error("请用桌面版Chrome或Edge打开此页面");
  port=await navigator.serial.requestPort();await port.open({baudRate:115200,dataBits:8,stopBits:1,parity:"none",bufferSize:8192,flowControl:"none"});
  writer=port.writable.getWriter();reader=port.readable.getReader();closing=false;base=null;servo=null;status=null;store.clear();lastDeviceTime=null;lastPhase=null;lastStateKey="";parser.buffer=new Uint8Array();
  readTask=(async()=>{try{for(;;){const {value,done}=await reader.read();if(done)break;if(value){rxCount+=value.length;text("rxCount","接收："+rxCount+" 字节");parser.push(value);}}}catch(e){if(!closing){notice("串口中断：模拟联调会在心跳超时后停止；请检查实物状态",true);log(e.message);}}finally{reader.releaseLock();reader=null;if(!closing)void disconnect(false);}})();
  await send(0);notice("串口已连接，等待ROBOT_MISSION状态。默认模式不会驱动机构。");log("连接USART1，115200 8N1");
 }catch(e){notice(e.message+"；检查旧上位机是否仍占用同一串口",true);if(port)await disconnect(false);}finally{busy=false;render();}
}
async function disconnect(stopTask=true){
 if(closing)return;
 cancelJob();
 if(stopTask&&writer&&active()){try{await send(26,M.control(0),true);}catch(e){log("停止请求未确认："+e.message);}}
 closing=true;rejectAll("串口已断开");
 try{if(reader)await reader.cancel();if(readTask)await readTask;if(writer){writer.releaseLock();writer=null;}if(port)await port.close();}catch(e){log(e.message);}
 finally{port=null;writer=null;reader=null;readTask=null;closing=false;base=null;status=null;servo=null;render();}
}
function stageIndex(s){if(!s)return -1;if(s.state===6)return 10;if(s.phase>=4)return s.phase+3;if(s.phase>=1)return s.phase+1;if(s.state===5)return s.rings>=4?6:5;if(s.state===1)return s.rings?1:0;return -1;}
function render(){
 const live=fresh(),running=!!active(),idle=live&&!running&&!base?.latched,mode=Number($("runMode").value),armed=$("physicalArm").checked;
 text("connection",!writer?"串口未连接":live?"已连接 · 状态更新中":"串口打开 · 等待有效状态");
 $("connect").disabled=!!port||busy;$("disconnect").disabled=!port;$("start").disabled=!idle||busy||base?.firmware!==3||(mode!==1&&(!armed||!profileReady()||!matched()));
 $("stop").disabled=!writer;$("emergency").disabled=!writer||!!base?.latched;$("runMode").disabled=running||busy;$("lineSpeed").disabled=running||busy;
 const reason=!live?"等待ROBOT_MISSION固件状态":base?.firmware!==3?"当前固件不是ROBOT_MISSION，请先烧录整车联调固件":base?.latched?"全部失能已锁存，复位F407后恢复":running?"任务由F407执行；编辑器已锁定，先停止任务再示教":mode===1?"流程空跑可不配置动作；需手动模拟四次色环与六次对准":!profileReady()?"逐组示教并勾选已检查；六个取放动作组至少需要一个机构动作":!matched()?"当前本地动作与设备RAM不一致，请下发全部动作组并核对":!armed?"检查实际机构后，勾选允许实物执行":"动作与设备校验一致，可以启动";
 text("startReason",reason);
 text("profileState",live&&matched()?"设备RAM与本地一致":"尚未核对 / 本地有修改");
 for(const id of ["upload","uploadGroup"])$(id).disabled=!idle||busy||base?.firmware!==3;
 $("testDry").disabled=!idle||busy||base?.firmware!==3;$("testGroup").disabled=!idle||busy||!armed||base?.firmware!==3;
 const injection=live&&running&&status.mode!==3;
 $("nextRing").disabled=!injection||![1,5].includes(status?.state)||busy;$("repeatRing").disabled=!injection||lastRingId===null||busy;$("centerTarget").disabled=!injection||status?.state!==3;
 $("confirmStep").disabled=!live||!status?.waitingConfirm||busy;
 for(const el of document.querySelectorAll("#prepareControls button"))el.disabled=!idle||busy;
 for(const el of document.querySelectorAll("#stepRows input,#stepRows select,#stepRows button,#addStep,#groupReviewed,#groupSelect,#ppr5,#ppr6,#pprConfirmed,#importProfile"))el.disabled=running||busy;
 if(!live){for(const id of ["state","phase","actionStep","target","dxLive","dyLive","degLive","alignedLive"])text(id,"—");text("fault","等待当前设备状态，旧数据不用于执行");for(const id of ["slotA","slotB","held","currentGroup"])text(id,"—");text("rings","— / 4");}
 else{
  text("state",M.stateNames[status.state]??status.state);text("modeBadge",["待命","流程空跑","模拟视觉＋实物","真实K230"][status.mode]??"—");text("runId","任务 #"+status.runId);
  text("rings",status.rings+" / 4");text("phase",status.phase?status.phase+" / 6":"循迹阶段");text("actionStep",status.groupCount?Math.min(status.step+1,status.groupCount)+" / "+status.groupCount:"—");text("target",status.phase<=3?(status.phase&&status.blockPhase===status.phase&&status.blockAge<500&&char(status.blockColor)!=="空"?char(status.blockColor):status.phase?"待识别":"—"):char(status.target));
  text("currentGroup",[2,4,9].includes(status.state)?M.groupNames[status.group]:status.state===3?"保持对位，等待连续新帧与停稳":M.stateNames[status.state]);
  text("fault",status.fault?M.faults[status.fault]:status.waitingConfirm?"等待人工确认；确认的是实际机构完成情况":"无故障");$("fault").className=status.fault?"bad":"";
  for(const id of ["slotA","slotB","held"]){text(id,char(status[id]));$(id).style.color=({R:"#ff919b",G:"#57d7c0",B:"#88bfff"})[char(status[id])]??"";}
  const blockLive=status.state===3&&status.blockAge<500;
  text("dxLive",blockLive?status.dx:"—");text("dyLive",blockLive?status.dy:"—");text("degLive",blockLive?(status.deg/100).toFixed(2):"—");text("alignedLive",blockLive?(status.aligned?"是":"否"):"—");
  text("lineLink","循迹视觉："+([1,5].includes(status.state)?status.lineAge<500?"输入更新中":"等待/断流":"未接管底盘"));
  text("blockLink","夹爪视觉："+(status.state===3?blockLive?"阶段"+status.blockPhase+" · "+char(status.blockColor):"等待当前阶段帧":"待命"));text("duplicates","重复/旧色环已忽略："+status.duplicates);
  if(status.middle!==undefined){const m=status.middle>>>0;const bf=m&255,started=!!(m&2),lf=(m>>>8)&255,rf=(m>>>24)&255,stage=(m>>>3)&3;
   const stageTxt=["接近直行","自动对准中","已对准停稳","巡线中(遇十字停)"][stage]||"接近直行";
   text("lineLink","循迹视觉："+([1,5].includes(status.state)?status.lineAge<500?"输入更新中":"等待/断流":"未接管底盘")+" · 帧"+lf+(m&4?" 已握上":" 无帧")+" RUN"+rf);
   text("blockLink","夹爪视觉："+(status.state===3?blockLive?"阶段"+status.blockPhase+" · "+char(status.blockColor):"待命")+" · 帧"+bf+(started?" 已放行直行":" 等待放行")+" · 第二块:"+stageTxt);}
 }
 const current=stageIndex(status);for(const el of document.querySelectorAll("[data-flow]")){const n=Number(el.dataset.flow);el.classList.toggle("current",live&&n===current);el.classList.toggle("done",live&&n<current);}
 text("firmware","固件："+(base?({1:"ROBOT_CAN",2:"ZDT42_VISION",3:"ROBOT_MISSION"})[base.firmware]??base.firmware:"—"));text("uptime","运行时间："+(base?(base.time/1000).toFixed(1)+" s":"—"));
 renderDevices();
 text("simulationState",!injection?"模拟输入未启用":!$("stream").checked?"模拟流已关闭；实物模式下将触发断流检查":"按当前阶段发送模拟流；同一时刻只保留一条待应答指令");
}
function renderDevices(){let count=0;for(const spec of DeviceMonitor.devices){const s=store.view(spec.id,performance.now(),!!writer),node=$("device-"+spec.id);if(s.online)count++;node.children[1].textContent=s.online?"在线 · "+s.status:"离线 / 等待反馈";node.children[1].className="device-online "+s.tone;node.children[2].textContent=Number.isFinite(s.values.position)?s.values.position.toFixed(2)+(spec.kind==="dm"?" rad":"°"):"—";}text("deviceCount",count+" / 9 在线");}
function persist(){try{localStorage.setItem("xgx-mission-profile-v1",JSON.stringify(profile));}catch(e){notice("保存失败："+e.message,true);}}
function touch(){persist();if(selectedGroup())$("groupReviewed").checked=!!selectedGroup().reviewed;render();}
function element(tag,textValue,cls){const e=document.createElement(tag);if(textValue!==undefined)e.textContent=textValue;if(cls)e.className=cls;return e;}
function field(parent,label,value,onchange,{min,max,step="any",type="number"}={}){const wrap=element("label",label),input=element("input");input.type=type;input.value=value??"";if(min!==undefined)input.min=min;if(max!==undefined)input.max=max;input.step=step;input.onchange=()=>{onchange(input.value.trim()===""?null:Number(input.value));touch();};wrap.appendChild(input);parent.appendChild(wrap);return input;}
function selectedGroup(){return profile.groups[Number($("groupSelect").value)];}
function buildEditor(){
 const group=selectedGroup(),gi=Number($("groupSelect").value);$("groupReviewed").checked=group.reviewed;$("stepRows").innerHTML="";
 if(!group.steps.length){$("stepRows").appendChild(element("p",gi%2?"尚无取放步骤。先逐项示教，再下发实物测试。":"空观察位：本阶段不移动机构。如需要改变相机姿态，在这里添加步骤。","hint"));}
 group.steps.forEach((s,index)=>{
  const card=element("article",undefined,"step-card"+(selectedStep===index?" selected":"")),head=element("div",undefined,"step-head"),fields=element("div",undefined,"step-fields");head.appendChild(element("strong","步骤 "+(index+1)));
  const select=element("select");for(const [type,name]of [[1,"5/6号绝对位置"],[2,"DM云台位置"],[3,"7/8号舵机角度"],[4,"等待"],[8,"人工确认"]]){const o=element("option",name);o.value=type;select.appendChild(o);}select.value=s.type;select.onchange=()=>{Object.assign(s,{type:Number(select.value),device:Number(select.value)===1?5:7,target:null,speed:Number(select.value)===2?.5:30,timedGrip:false});group.reviewed=false;touch();buildEditor();};head.appendChild(select);
  for(const [label,fn]of [["上移",()=>{if(index){[group.steps[index-1],group.steps[index]]=[s,group.steps[index-1]];selectedStep=index-1;}}],["下移",()=>{if(index+1<group.steps.length){[group.steps[index+1],group.steps[index]]=[s,group.steps[index+1]];selectedStep=index+1;}}],["删除",()=>group.steps.splice(index,1)]]){const b=element("button",label);b.onclick=()=>{fn();group.reviewed=false;touch();buildEditor();};head.appendChild(b);}
  card.appendChild(head);card.appendChild(fields);
  if(s.type===1||s.type===3){const label=element("label",s.type===1?"轴地址":"舵机"),dev=element("select");for(const id of s.type===1?[5,6]:[7,8]){const o=element("option",id+(id===7?" · 转盘":id===8?" · 夹爪":" · 龙门架"));o.value=id;dev.appendChild(o);}dev.value=s.device;dev.onchange=()=>{s.device=Number(dev.value);s.target=null;s.timedGrip=false;group.reviewed=false;touch();buildEditor();};label.appendChild(dev);fields.appendChild(label);}
  if([1,2,3].includes(s.type))field(fields,s.type===1?"目标绝对脉冲":s.type===2?"目标位置 rad":"目标角度 °",s.target,v=>{s.target=v;group.reviewed=false;},{min:s.type===3?0:undefined,max:s.type===3?240:undefined,step:s.type===1?1:"any"});
  if(s.type===1||s.type===2)field(fields,s.type===1?"速度 RPM":"速度上限 rad/s",s.speed,v=>{s.speed=v;group.reviewed=false;},{min:s.type===1?1:0,step:"any"});
  if(s.type===1)field(fields,"加速度档位",s.acc,v=>{s.acc=v;group.reviewed=false;},{min:0,max:255,step:1});
  if(s.type===3||s.type===4)field(fields,s.type===3?"运行时间 ms":"等待时间 ms",s.duration,v=>{s.duration=v;group.reviewed=false;},{min:0,max:30000,step:1});
  field(fields,"步骤超时 ms",s.timeout,v=>{s.timeout=v;group.reviewed=false;},{min:500,max:120000,step:100});
  if(s.type===3&&s.device===8){const label=element("label",undefined,"check"),check=element("input");check.type="checkbox";check.checked=!!s.timedGrip;check.onchange=()=>{s.timedGrip=check.checked;group.reviewed=false;touch();};label.appendChild(check);label.appendChild(element("span","按时夹持：仍需新鲜反馈，不代表已抓牢"));card.appendChild(label);}
  const buttons=element("div",undefined,"buttons");
  if([1,2,3].includes(s.type)){const teach=element("button","读取当前反馈填入此步");teach.onclick=()=>{try{teachStep(s);group.reviewed=false;touch();buildEditor();}catch(e){notice(e.message,true);}};buttons.appendChild(teach);}
  const single=element("button","只执行本步·实物");single.onclick=()=>task(()=>testGroup(true,index));buttons.appendChild(single);card.appendChild(buttons);$("stepRows").appendChild(card);
 });render();
}
function teachStep(s){
 if(!fresh()||active())throw Error("先停止任务并连接新鲜设备反馈");
 const id=s.type===1?String(s.device-1):s.type===2?"dm":"servo"+s.device,view=store.view(id,performance.now(),!!writer);
 if(!view.online||!Number.isFinite(view.values.position))throw Error("该设备位置反馈过期或离线");
 if(s.type===1){if(!profile.pprConfirmed)throw Error("请先核对并确认每转脉冲数");s.target=Math.round(view.values.position*profile.ppr[String(s.device)]/360);}
 else s.target=Number(view.values.position.toFixed(s.type===2?3:2));
 notice("已读取当前反馈作为目标；请检查坐标与行程后再执行。不能把新填入的目标直接视为已标定动作。");
}
async function uploadGroup(index){const g=profile.groups[index];const steps=g.steps.map((s,i)=>M.step(index,i,s,profile));await transact(27,M.groupHeader(index,steps.length));for(const p of steps)await transact(27,p);await transact(27,M.groupHeader(index,steps.length,true));}
async function uploadAll(){
 M.validateProfile(profile);if(!fresh()||active())throw Error("先停止任务并连接联调固件");
 await transact(26,M.control(8));for(let gi=0;gi<12;gi++){notice("正在下发动作组 "+(gi+1)+" / 12");await uploadGroup(gi);}const expected=M.hash(profile),started=performance.now();
 while(performance.now()-started<1500){if(status?.profileMask===4095&&status.profileHash===expected){notice("12组动作已由F407核对，RAM与本地一致；复位后须重新下发。");log("动作组核对成功，hash="+expected.toString(16));return;}await new Promise(r=>setTimeout(r,30));}
 throw Error("已收到命令应答，但尚未核对设备RAM，请检查状态或重新下发");
}
async function testGroup(physical,index=null){
 if(!fresh()||active())throw Error("先停止当前任务");const gi=Number($("groupSelect").value),g=selectedGroup();
 if(physical&&(!$("physicalArm").checked||!g.reviewed))throw Error("先检查本组位置，勾选“本组已经示教检查”和“允许实物执行”");
 if(index!==null&&index>=g.steps.length)throw Error("步骤不存在");
 await uploadGroup(gi);lastBeat=performance.now();await transact(26,M.control(physical?6:7,{group:gi,armed:physical,single:index!==null,index:index??0}));notice(physical?"正在实物测试动作组；可随时停止任务":"正在空跑动作组，不执行机构运动");
}
async function start(){
 if(!fresh()||base.firmware!==3)throw Error("请连接ROBOT_MISSION固件");const mode=num("runMode");
 if(mode!==1&&(!matched()||!profileReady()||!$("physicalArm").checked))throw Error("实物运行前须完成动作组示教、下发核对及实物执行确认");
 profile.speed=num("lineSpeed");persist();await transact(26,M.control(9,{speed:profile.speed}));ringId=0;lastRingId=null;lastPhase=null;lastBeat=performance.now();
 await transact(26,M.control(mode,{armed:mode!==1,hash:localHash()??0,session:crypto.getRandomValues(new Uint32Array(1))[0]||1}));notice(mode===1?"流程空跑已启动：模拟第1、第2个色环，然后每次对准当前目标":"整车任务已启动，按当前模式接收视觉输入");log("启动方式 "+mode+"，循迹速度 "+profile.speed+" mm/s");
}
function offsetTarget(){$("simDx").value=40;$("simDy").value=30;$("simDeg").value=0;$("simAligned").checked=false;$("simState").value=1;}
async function nextRing(repeat=false){if(!fresh()||!active()||status.mode===3)throw Error("当前模式不允许模拟色环");const id=repeat?lastRingId:++ringId;if(id===null)throw Error("还没有色环事件");await transact(28,M.ring(id,$("ringColor").value,status.runId));if(!repeat)lastRingId=id;log((repeat?"重复色环ID ":"模拟色环ID ")+id);}
async function background(){
 if(!fresh()||!active()||status.mode===3||busy||pending.size)return;
 const now=performance.now();
 try{
  if(now-lastBeat>=500){lastBeat=now;await send(26,M.control(4));return;}
  if(!$("stream").checked||now-lastInput<Math.max(20,Number($("interval").value)||20))return;lastInput=now;
  if([1,5].includes(status.state))await send(28,M.line(num("lineError"),$("lostLine").checked?2:0,status.runId));
  else if(status.state===3)await send(28,M.block(status.phase,$("simColor").value,num("simDx"),num("simDy"),num("simDeg"),$("simAligned").checked,num("simState"),status.runId));
 }catch(e){notice("模拟输入失败："+e.message,true);log(e.message);}
}
function download(name,data,type="application/json"){const url=URL.createObjectURL(new Blob([data],{type})),a=document.createElement("a");a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
$('connect').onclick=connect;$('disconnect').onclick=()=>disconnect();$('start').onclick=()=>task(start);
$('stop').onclick=()=>stopNow();
$('emergency').onclick=()=>stopNow(true);
$('confirmStep').onclick=()=>task(()=>transact(26,M.control(5)));
$('nextRing').onclick=()=>task(()=>nextRing());$('repeatRing').onclick=()=>task(()=>nextRing(true));
$('centerTarget').onclick=()=>{$('simDx').value=0;$('simDy').value=0;$('simDeg').value=0;$('simAligned').checked=true;$('simState').value=2;};$('offsetTarget').onclick=offsetTarget;
for(const id of ['runMode','physicalArm'])$(id).onchange=render;
$('groupSelect').onchange=()=>{selectedStep=0;buildEditor();};$('groupReviewed').onchange=()=>{selectedGroup().reviewed=$('groupReviewed').checked;touch();};
$('addStep').onclick=()=>{const group=selectedGroup();if(group.steps.length>=16){notice("每组最多16步",true);return;}group.steps.push({type:4,device:7,target:null,speed:30,acc:100,duration:500,timeout:15000,timedGrip:false});group.reviewed=false;touch();buildEditor();};
$('upload').onclick=()=>task(uploadAll);$('uploadGroup').onclick=()=>task(async()=>{await uploadGroup(Number($('groupSelect').value));notice("当前组下发完成；完整流程仍需全部组核对");});
$('testDry').onclick=()=>task(()=>testGroup(false));$('testGroup').onclick=()=>task(()=>testGroup(true));
$('saveProfile').onclick=()=>{persist();notice("动作已保存到当前浏览器，建议同时导出JSON备份");};
$('exportProfile').onclick=()=>download("xgx-mission-actions.json",JSON.stringify(profile,null,2));
$('importProfile').onchange=async event=>{try{const file=event.target.files[0];if(!file)return;if(file.size>1000000)throw Error("动作文件过大");const next=M.validateProfile(JSON.parse(await file.text()));profile=next;persist();populate();notice("动作文件已载入本地；需要重新下发并核对设备RAM");}catch(e){notice(e.message,true);}};
for(const id of [5,6])$('ppr'+id).onchange=()=>{profile.ppr[String(id)]=num('ppr'+id);profile.pprConfirmed=false;$('pprConfirmed').checked=false;profile.groups.forEach(g=>g.reviewed=false);touch();};
$('pprConfirmed').onchange=()=>{profile.pprConfirmed=$('pprConfirmed').checked;touch();};
for(const button of document.querySelectorAll('#prepareControls button'))button.onclick=()=>task(async()=>{if(active())throw Error("先停止任务");await transact(11);await transact(Number(button.dataset.action),{address:Number(button.dataset.device)||5});notice("固件已接受准备命令，请等待实际使能/模式反馈");});
$('clearLog').onclick=()=>{logs.length=0;text('log','');};$('exportLog').onclick=()=>download('xgx-mission-log.txt',logs.join('\r\n'),'text/plain;charset=utf-8');
function populate(){
 $('groupSelect').innerHTML='';profile.groups.forEach((g,i)=>{const option=element('option',(i+1)+' · '+g.name);option.value=i;$('groupSelect').appendChild(option);});$('groupSelect').value='0';
 $('ppr5').value=profile.ppr[5];$('ppr6').value=profile.ppr[6];$('pprConfirmed').checked=!!profile.pprConfirmed;$('lineSpeed').value=profile.speed??80;buildEditor();
}
for(const spec of DeviceMonitor.devices){const card=element('article',undefined,'device-chip');card.id='device-'+spec.id;card.appendChild(element('strong',spec.id==='servo7'?'7号 · 转盘':spec.id==='servo8'?'8号 · 夹爪':spec.name));card.appendChild(element('div','离线 / 等待反馈','device-online off'));card.appendChild(element('small','—'));$('devices').appendChild(card);}
populate();setInterval(()=>{render();void background();},20);
window.addEventListener('beforeunload',()=>{if(writer&&active())void send(26,M.control(0),true).catch(()=>{});});
