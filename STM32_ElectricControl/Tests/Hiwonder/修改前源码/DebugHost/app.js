"use strict";
const $=id=>document.getElementById(id),P=RobotProtocol;
let port=null,reader=null,writer=null,readTask=null,closing=false,connecting=false;
let snapshot=null,lastTelemetry=0,crcErrors=0,records=[],logs=[],sequence=crypto.getRandomValues(new Uint32Array(1))[0];
let driveTimer=null,driveToken=0,activeDrive=null;
const ACK_TIMEOUT_MS=2000,ACK_RETRY_MS=150,MAX_ACK_RETRIES=2,DRIVE_REFRESH_MS=100;
let actionBusy=false,ackRetries=0;
let serialRxBytes=0,serialFrames=0;
let deviceConfig=null,deviceConfigMs=0;
let pendingAcceleration=null,accelerationTimer=null;
function cancelAcceleration(message){
 clearTimeout(accelerationTimer);accelerationTimer=null;pendingAcceleration=null;
 text("accelStatus",message);
}
function showAcceleration(){
 const valid=fresh()&&deviceConfig?.motion&&performance.now()-deviceConfigMs<2000;
 text("accelDevice",valid?deviceConfig.motion[4].toFixed(0)+" mm/s²":"等待新固件回读");
 if(pendingAcceleration?.accepted&&valid&&deviceConfigMs>=pendingAcceleration.started&&Math.abs(deviceConfig.motion[4]-pendingAcceleration.value)<0.01){
  text("accelStatus","已回读确认："+pendingAcceleration.value+" mm/s²");
  clearTimeout(accelerationTimer);pendingAcceleration=null;
 }
}
const pending=new Map(),canvas=$("chart"),ctx=canvas.getContext("2d");
const labels={0:"握手",1:"龙门架使能",2:"龙门架失能",3:"相对定位",4:"绝对定位",5:"云台使能",6:"云台位置速度",7:"云台失能",8:"全部失能",9:"底盘速度",10:"底盘停车",11:"手动控制",12:"视觉循迹",13:"PID 参数",14:"物块对位",15:"退出物块",16:"横移校准",17:"云台使能 ID",18:"龙门架增量点动",19:"直行与缓启动"};
const results={"0":"空闲","1":"已发送","2":"电机 ACK","-1":"参数错误","-2":"无状态","-3":"未就绪","-4":"发送失败","-5":"应答超时","-6":"电机拒绝"};
const stateLabels={0:"失能",1:"使能",8:"过压",9:"欠压",10:"过流",11:"MOS 过温",12:"电机过温",13:"通信丢失",14:"过载"};
function text(id,value){$(id).textContent=value;}
function notify(message,bad=false){text("notice",message);$("notice").classList.toggle("error",bad);}
function log(message){logs.push(new Date().toLocaleTimeString()+"  "+message);if(logs.length>200)logs.shift();text("log",logs.join("\n"));$("log").scrollTop=$("log").scrollHeight;}
function fresh(){return writer&&snapshot&&performance.now()-lastTelemetry<1200;}
function manualReady(){return fresh()&&!snapshot.latched&&!snapshot.vision&&!snapshot.block;}
function number(id){const input=$(id);if(!input.checkValidity()||input.value.trim()==="")throw Error("请检查参数 "+id);return Number(input.value);}
function refreshButtons(){
 const live=!!fresh(),manual=!!manualReady(),locked=!!snapshot?.latched;
 for(const el of document.querySelectorAll("[data-drive],#stop,#axisEnable,#axisDisable,#moveAxis,#dmEnable,#dmDisable,#moveDm"))el.disabled=!manual;
 const controllable=live&&!locked;
 for(const id of ["axisEnable","axisDisable","moveAxis","dmEnable","dmDisable","moveDm","applyDmRoute"])$(id).disabled=!controllable||actionBusy;
 $("applyAccel").disabled=!controllable||actionBusy||!!pendingAcceleration;
 $("readAccel").disabled=!live||!!pendingAcceleration;
 for(const id of ["manual","readGains","setGains","startVision"])$(id).disabled=!live||locked||(id!=="manual"&&snapshot?.firmware!==2);
 $("copyPosition").disabled=!live||!snapshot?.dm.online;
 $("startVision").disabled=!live||locked||snapshot?.firmware!==2||snapshot?.vision||snapshot?.blockOnly;
 $("emergency").disabled=!writer||locked;
 $("connect").disabled=!!port||connecting;$("disconnect").disabled=!port;
}
function finishPending(seq,error){const item=pending.get(seq);if(!item)return;clearTimeout(item.timer);clearTimeout(item.retryTimer);pending.delete(seq);if(error)item.reject(error);else item.resolve();}
function rejectPending(reason){for(const seq of [...pending.keys()])finishPending(seq,Error(reason));}
async function send(action,args={}){
 if(!writer||((action!==8&&action!==0)&&!fresh()))throw Error("设备反馈未就绪，请检查固件和串口");
 const seq=sequence=(sequence+1)>>>0,bytes=P.command(seq,action,args),serialWriter=writer;
 const ack=new Promise((resolve,reject)=>{
  const timer=setTimeout(()=>{
   const detail=serialRxBytes===0?"电脑未收到串口数据，请核对 USB-TTL 的 RXD→PB6":serialFrames===0?"收到串口字节，但未识别到有效协议帧，请查看最近接收和 CRC 错误":"请核对 MCU 应答及串口错误计数";
   finishPending(seq,Error(labels[action]+"应答超时："+detail));
  },ACK_TIMEOUT_MS);
  pending.set(seq,{resolve,reject,timer,action,started:performance.now(),retries:0,retryTimer:null});
 });
 // Attach error handling immediately even if a serial write itself fails.
 ack.catch(()=>{});
 // Only handshake, velocity and stop are retried. Position/mode/enable commands
 // remain single-shot. Same sequence lets firmware replay ACK without execution.
 function retryLater(){
  const item=pending.get(seq);if(!item||![0,9,10].includes(action)||item.retries>=MAX_ACK_RETRIES)return;
  item.retryTimer=setTimeout(async()=>{
   if(!pending.has(seq)||writer!==serialWriter||!fresh()||(action===9&&!activeDrive))return;
   item.retries++;ackRetries++;text("ackRetries",ackRetries);
   try{await serialWriter.write(bytes);retryLater();}catch(error){finishPending(seq,error);}
  },ACK_RETRY_MS);
 }
 try{await serialWriter.write(bytes);retryLater();}catch(error){finishPending(seq,error);throw error;}
 if(action!==9)log("发送 "+labels[action]+" #"+seq);
 return ack;
}
async function act(action,args={}){
 const exclusive=action!==8&&action!==10;
 if(exclusive&&actionBusy){notify("上一条机构命令正在等待应答，请稍候",true);return;}
 if(exclusive){actionBusy=true;refreshButtons();}
 try{
  if([1,2,3,4,5,6,7,16,17,18,19].includes(action)){
   cancelDrive(true);
   await send(11); // Explicitly stop either vision controller before mechanisms.
  }
  if([3,4,18].includes(action)){
   const axis=snapshot.motors[args.address-1];
   if(!axis?.online||axis.age>1200)throw Error("该轴状态过期或离线，请检查 CAN1");
   if(!(axis.flags&1)||(axis.flags&12))throw Error("该轴未使能或堵转：先使能并等待反馈");
  }
  if(action===6&&(!snapshot.dm.online||snapshot.dm.state!==1))throw Error("DM4310 尚未反馈使能：先点使能并等待反馈");
  await send(action,args);
  notify(action===8?"已锁存全部失能，复位 F407 后恢复控制":labels[action]+"已由固件接受，执行结果请看电机反馈");
  return true;
 }
 catch(error){notify(error.message,true);log(error.message);return false;}
 finally{if(exclusive){actionBusy=false;refreshButtons();}}
}
function received(frame){
 serialFrames++;text("serialFrames",serialFrames);
 if(frame.kind===33&&(frame.payload.length===72||frame.payload.length===96)){
  const v=new DataView(frame.payload.buffer,frame.payload.byteOffset,frame.payload.byteLength);
  const version=v.getUint32(0,true);if(!((version===1&&frame.payload.length===72)||(version===2&&frame.payload.length===96)))return;
  deviceConfig={revision:v.getUint32(4,true),trim:[0,1].map(d=>Array.from({length:6},(_,i)=>v.getFloat32(8+d*24+i*4,true))),tx:v.getUint32(56,true),init:v.getUint32(60,true),route:v.getUint32(64,true)};
  deviceConfig.motion=version===2?Array.from({length:6},(_,i)=>v.getFloat32(72+4*i,true)):null;
  deviceConfigMs=performance.now();
  showAcceleration();refreshButtons();
  text("dmDiagnostic","CAN2 初始化 "+(deviceConfig.init===0?"成功":"失败")+" · 累计发送 "+deviceConfig.tx+" · 使能/失能 ID 0x"+deviceConfig.route.toString(16).toUpperCase());
  return;
 }
 if(frame.kind===17&&frame.payload.length===8){
  const item=pending.get(frame.seq);if(!item)return;
  const result=new DataView(frame.payload.buffer,frame.payload.byteOffset).getInt8(1);
  if(frame.payload[0]!==item.action){finishPending(frame.seq,Error("命令回执不匹配"));return;}
  text("ackLatency",Math.round(performance.now()-item.started)+" ms");
  if(result===1){finishPending(frame.seq);if(item.action!==9)log("固件接受 "+labels[item.action]);}
  else finishPending(frame.seq,Error(labels[item.action]+(result===-2?"：命令槽忙":result===-3?"：被失能请求取消":result===-4?"：龙门架反馈离线或过期":result===-5?"：龙门架未使能或堵转":result===-6?"：底盘参数无效或解算轮速超出Emm协议3000 RPM，已停车，未降低速度执行":"：固件拒绝，请检查控制模式、使能及参数")));
 }else if(frame.kind===32){
  try{
   const next=P.telemetry(frame.payload);
   if(snapshot&&next.time<snapshot.time&&snapshot.time-next.time<0xf0000000){cancelDrive(false);rejectPending("设备已复位");cancelAcceleration("设备已复位，加速度恢复300，请重新读取");records=[];deviceConfig=null;log("检测到 F407 复位，缓启动加速度恢复源码默认值");}
   snapshot=next;lastTelemetry=performance.now();records.push(next);if(records.length>6000)records.shift();
   render();refreshButtons();
  }catch(error){notify(error.message,true);log(error.message);}
 }
}
const parser=new P.Parser(received,error=>{crcErrors++;text("crcErrors",crcErrors);log(error);});
function serialChunk(value){
 serialRxBytes+=value.length;text("serialRxBytes",serialRxBytes);
 text("rawRx",Array.from(value.subarray(0,16),b=>b.toString(16).padStart(2,"0").toUpperCase()).join(" "));
 parser.push(value);
}
async function connect(){
 if(connecting||port)return;connecting=true;refreshButtons();
 try{
  if(!("serial" in navigator))throw Error("请在桌面版 Chrome 或 Edge 中打开上位机");
  port=await navigator.serial.requestPort();await port.open({baudRate:115200,dataBits:8,stopBits:1,parity:"none",bufferSize:8192,flowControl:"none"});
  writer=port.writable.getWriter();reader=port.readable.getReader();
  snapshot=null;deviceConfig=null;records=[];lastTelemetry=0;parser.buffer=new Uint8Array();closing=false;
  serialRxBytes=0;serialFrames=0;crcErrors=0;ackRetries=0;
  for(const id of ["serialRxBytes","serialFrames","crcErrors","ackRetries"])text(id,0);
  text("rawRx","—");text("ackLatency","—");
  log("串口已打开，115200 8N1");notify("等待 F407 状态帧。请烧录 ROBOT_CAN 或 ZDT42_VISION，并让程序运行。");
  readTask=(async()=>{
   try{while(true){const {value,done}=await reader.read();if(done)break;if(value)serialChunk(value);}}
   catch(error){if(!closing){log("串口读取失败 "+error.message);notify("串口连接中断，底盘将在指令超时后停车",true);}}
   finally{reader.releaseLock();reader=null;if(!closing)void disconnect();}
  })();
  void send(0).catch(error=>notify(error.message,true));
 }catch(error){notify(error.message,true);log(error.message);if(port)await disconnect();}
 finally{connecting=false;refreshButtons();}
}
async function disconnect(){
 if(closing)return;closing=true;
 cancelDrive(false);rejectPending("串口已断开");cancelAcceleration("串口已断开，重新连接后读取设备值");deviceConfig=null;
 try{
  if(reader)await reader.cancel();
  if(readTask)await readTask;
  if(writer){writer.releaseLock();writer=null;}
  if(port)await port.close();
 }catch(error){log("关闭串口 "+error.message);}
 finally{port=null;writer=null;readTask=null;snapshot=null;lastTelemetry=0;closing=false;refreshButtons();render();log("串口已断开");}
}
function driveArgs(direction){
 const speed=number("driveSpeed"),turn=number("turnSpeed");
 const table={forward:{vx:speed},back:{vx:-speed},left:{vy:speed},right:{vy:-speed},ccw:{omega:turn},cw:{omega:-turn}};
 return table[direction];
}
function cancelDrive(sendStop=true){
 const wasActive=activeDrive!==null||driveTimer!==null;
 driveToken++;clearInterval(driveTimer);driveTimer=null;
 if(activeDrive)activeDrive.classList.remove("pressed");activeDrive=null;
 for(const [seq,item] of pending)if(item.action===9)finishPending(seq,Error("底盘按键已释放"));
 if(wasActive&&sendStop&&writer)void act(10);
}
async function driveStart(button){
 if(!manualReady())return;
 cancelDrive(false);const token=++driveToken;activeDrive=button;button.classList.add("pressed");
 try{
  const args=driveArgs(button.dataset.drive);
  const pulse=()=>{
   if(token!==driveToken)return;
   if(!manualReady()){cancelDrive(true);return;}
   if(actionBusy||pending.size)return; // One command in flight; never build a motion backlog.
   void send(9,args).catch(error=>{
    if(token!==driveToken)return;
    cancelDrive(false);
    // Stop without an act() success notice overwriting the velocity rejection.
    if(writer)void send(10).catch(stopError=>log(stopError.message));
    notify(error.message,true);log(error.message);
   });
  };
  driveTimer=setInterval(pulse,DRIVE_REFRESH_MS);pulse();
 }catch(error){if(token===driveToken){cancelDrive(true);notify(error.message,true);}}
}
function render(){
 const live=!!fresh();
 showAcceleration();
 $("linkDot").classList.toggle("online",live);
 text("connection",port?(live?"已连接 · 115200":"串口已打开 · 等待反馈"):"串口未连接");
 if(!snapshot){
 for(const id of ["firmware","mode","uptime","dmFeedback","dmVelocity","dmTorque","dmTemperature","dmId","lineError","lineSteer","lineFrames"])text(id,"—");
 text("freshness",!port?"等待设备":serialRxBytes?"已收 "+serialRxBytes+" 字节 · 等待有效状态":"尚未收到串口数据");text("dmState","离线");
 for(const row of document.querySelectorAll("#motorRows tr"))for(let i=1;i<row.children.length;i++){row.children[i].textContent="—";row.children[i].className="off";}
 return;
}
 text("firmware",snapshot.firmware===2?"ZDT42_VISION":"ROBOT_CAN");
 text("mode",snapshot.latched?"已锁存失能":snapshot.block?"物块对位":snapshot.vision?"视觉循迹":"手动调试");
 text("uptime",(snapshot.time/1000).toFixed(1)+" s");
 text("freshness",live?"状态接收中":("反馈超时 "+Math.round(performance.now()-lastTelemetry)+" ms"));
 for(const row of snapshot.motors){
  const cells=$("motor"+row.id).children,online=live&&row.online;
  const values=[row.id,online?"在线":"离线",!online?"—":(row.flags&12)?"堵转":(row.flags&1)?"使能":"失能",
   online?row.speed:"—",online?row.position.toFixed(2):"—",online?row.error.toFixed(2):"—",row.age,
   results[row.result]??row.result,row.done];
  values.forEach((value,n)=>{cells[n].textContent=value;});
  cells[1].className=online?"good":"off";cells[2].className=(row.flags&12)?"bad":(row.flags&1)?"good":"off";
 }
 const dm=snapshot.dm;
 text("dmState",live&&dm.online?(stateLabels[dm.state]??dm.state):"离线");
 for(const [id,value] of [["dmFeedback",dm.position],["dmVelocity",dm.speed],["dmTorque",dm.torque]])text(id,live&&dm.online?value.toFixed(3):"—");
 text("dmTemperature",dm.online?dm.mos+" / "+dm.rotor+" °C":"—");text("dmId",dm.online?"0x"+dm.feedback.toString(16).toUpperCase():"—");
 text("dmAge",dm.age+" ms · 发送错误 "+dm.errors);
 for(const key of ["serialErrors","dropped","canErrors","badReplies"])text(key,snapshot[key]);
 text("lineError",snapshot.line.error);text("lineSteer",snapshot.line.steer);text("lineFrames",snapshot.line.frames);
}
function selectedValue(record){
 const motor=$("plotMotor").value,signal=$("plotSignal").value;
 if(motor==="line")return signal==="error"?record.line.error:record.line.steer;
 const entry=motor==="dm"?record.dm:record.motors[Number(motor)];
 if(!entry.online)return null;return entry[signal]??null;
}
function draw(){
 const width=canvas.clientWidth,height=canvas.clientHeight,dpr=window.devicePixelRatio||1;
 if(canvas.width!==Math.round(width*dpr)||canvas.height!==Math.round(height*dpr)){canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);}
 ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);
 const left=48,right=12,top=12,bottom=24,plotW=width-left-right,plotH=height-top-bottom;
 const data=records.slice(-300).map(r=>({time:r.time,value:selectedValue(r)}));
 const valid=data.filter(p=>Number.isFinite(p.value));
 let lo=valid.length?Math.min(...valid.map(p=>p.value)):0,hi=valid.length?Math.max(...valid.map(p=>p.value)):1;
 const pad=Math.max((hi-lo)*0.15,0.1);lo-=pad;hi+=pad;
 ctx.font='11px "Segoe UI"';ctx.lineWidth=1;
 for(let n=0;n<=4;n++){const y=top+plotH*n/4;ctx.strokeStyle="#263346";ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(width-right,y);ctx.stroke();ctx.fillStyle="#7d90a9";ctx.fillText((hi-(hi-lo)*n/4).toFixed(1),2,y+4);}
 if(!valid.length){ctx.fillStyle="#7d90a9";ctx.textAlign="center";ctx.fillText("等待设备反馈",width/2,height/2);ctx.textAlign="start";}
 else{
  const end=data[data.length-1].time;ctx.strokeStyle="#56dac4";ctx.lineWidth=2;ctx.beginPath();let started=false;
  for(const point of data){if(!Number.isFinite(point.value)){started=false;continue;}const x=left+plotW*(1-(end-point.time)/30000),y=top+plotH*(hi-point.value)/(hi-lo);if(started)ctx.lineTo(x,y);else{ctx.moveTo(x,y);started=true;}}
  ctx.stroke();
 }
 ctx.fillStyle="#7d90a9";ctx.fillText("−30 s",left,height-4);ctx.fillText("现在",width-36,height-4);
 const motor=$("plotMotor").value,signal=$("plotSignal").value;
 text("plotUnit",motor==="line"?(signal==="error"?"px":"steer"):motor==="dm"?(signal==="position"?"rad":signal==="speed"?"rad/s":"—"):(signal==="speed"?"RPM":"°"));
 const latest=snapshot?selectedValue(snapshot):null;text("plotValue",fresh()&&Number.isFinite(latest)?latest.toFixed(2):"—");
 text("plotLegend",$("plotMotor").selectedOptions[0].text+" · "+$("plotSignal").selectedOptions[0].text);
}
$("connect").onclick=connect;$("disconnect").onclick=disconnect;
$("manual").onclick=()=>act(11);$("emergency").onclick=()=>{cancelDrive(false);void act(8);};
$("stop").onclick=()=>{cancelDrive(false);void act(10);};
for(const button of document.querySelectorAll("[data-drive]")){
 button.addEventListener("pointerdown",event=>{event.preventDefault();button.setPointerCapture(event.pointerId);void driveStart(button);});
 button.addEventListener("pointerup",()=>cancelDrive(true));button.addEventListener("pointercancel",()=>cancelDrive(true));
 button.addEventListener("keydown",event=>{if((event.code==="Space"||event.code==="Enter")&&!event.repeat){event.preventDefault();void driveStart(button);}});
 button.addEventListener("keyup",event=>{if(event.code==="Space"||event.code==="Enter")cancelDrive(true);});
}
window.addEventListener("blur",()=>cancelDrive(true));
document.addEventListener("visibilitychange",()=>{if(document.hidden)cancelDrive(true);});
window.addEventListener("keydown",event=>{if(event.code==="Escape"){cancelDrive(false);if(writer)void act(8);}});
for(const button of document.querySelectorAll("[data-tab]"))button.onclick=()=>{
 cancelDrive(true);
 for(const el of document.querySelectorAll("[data-tab],.tab"))el.classList.toggle("active",el.dataset.tab===button.dataset.tab||el.id===button.dataset.tab);
};
function bind(id,action,args=()=>({})){ $(id).onclick=()=>{try{void act(action,args());}catch(error){notify(error.message,true);}}; }
bind("axisEnable",1,()=>({address:number("axis")}));bind("axisDisable",2,()=>({address:number("axis")}));
$("moveAxis").onclick=()=>{try{const action=number("positionMode"),args={address:number("axis"),rpm:number("axisSpeed"),acc:number("acc"),pulses:number("pulses")};log("位置请求：轴 "+args.address+" · "+labels[action]+" · "+args.pulses+" 脉冲 · "+args.rpm+" RPM");void act(action,args);}catch(error){notify(error.message,true);}};
bind("dmEnable",5);bind("dmDisable",7);bind("moveDm",6,()=>{const velocity=number("dmSpeed");if(velocity<=0)throw Error("云台速度上限必须大于0");return {position:number("dmPosition"),velocity};});
bind("applyDmRoute",17,()=>({address:number("dmRoute")}));
$("readAccel").onclick=()=>{
 if(pendingAcceleration){text("accelStatus","正在等待本次应用回读，请稍候");return;}
 if(!fresh()||!deviceConfig?.motion||performance.now()-deviceConfigMs>2000){text("accelStatus","尚无当前设备回读，请确认运行的是支持缓启动的固件");return;}
 $("rampAccel").value=deviceConfig.motion[4].toFixed(0);text("accelStatus","已填入设备当前值");
};
$("applyAccel").onclick=async()=>{
 if(actionBusy||pendingAcceleration)return;
 let request=null;
 try{
  const value=number("rampAccel");
  if(value<20||value>1000)throw Error("加速度范围为20～1000 mm/s²");
  if(!fresh()||!deviceConfig?.motion||performance.now()-deviceConfigMs>2000)throw Error("缺少当前设备回读，请先连接并运行新固件");
  request={value,started:performance.now(),accepted:false};pendingAcceleration=request;
  text("accelStatus","正在应用，底盘将先停车…");refreshButtons();
  const ok=await act(19,{motion:[0,0,0,0,value,0]});
  if(pendingAcceleration!==request)return;
  if(!ok){pendingAcceleration=null;text("accelStatus","未应用成功，请查看通信记录");refreshButtons();return;}
  pendingAcceleration.accepted=true;text("accelStatus","固件已接受，正在核对设备回读…");showAcceleration();
  if(pendingAcceleration)accelerationTimer=setTimeout(()=>{pendingAcceleration=null;text("accelStatus","尚未确认设备回读，请检查连接，或重新读取");refreshButtons();},2000);
  refreshButtons();
 }catch(e){if(request&&pendingAcceleration!==request)return;cancelAcceleration(e.message);notify(e.message,true);refreshButtons();}
};
$("copyPosition").onclick=()=>{$("dmPosition").value=snapshot.dm.position.toFixed(3);};
bind("startVision",12);
$("readGains").onclick=()=>{if(snapshot)for(const key of ["kp","ki","kd"])$(key).value=snapshot.line[key];};
bind("setGains",13,()=>({vx:number("kp"),vy:number("ki"),omega:number("kd")}));
$("clear").onclick=()=>{logs=[];text("log","");};
$("export").onclick=()=>{
 if(!records.length){notify("当前没有反馈可导出",true);return;}
 const lines=["time_ms,motor,online,position,speed,position_error,flags_or_state,command_result,done_count"];
 for(const r of records){for(const m of r.motors)lines.push([r.time,m.id,m.online?1:0,m.position,m.speed,m.error,m.flags,m.result,m.done].join(","));
 lines.push([r.time,"DM4310",r.dm.online?1:0,r.dm.position,r.dm.speed,"",r.dm.state,"",""].join(","));}
 const url=URL.createObjectURL(new Blob(["\uFEFF"+lines.join("\r\n")],{type:"text/csv;charset=utf-8"})),a=document.createElement("a");a.href=url;a.download="xgx-feedback-"+new Date().toISOString().replace(/[:.]/g,"-")+".csv";a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};
for(let n=1;n<=6;n++){const tr=document.createElement("tr");tr.id="motor"+n;for(let i=0;i<9;i++){const td=document.createElement("td");td.textContent=i===0?n:"—";tr.appendChild(td);}$("motorRows").appendChild(tr);}
setInterval(()=>{if(!fresh()&&activeDrive)cancelDrive(true);render();refreshButtons();draw();},250);
if(!("serial" in navigator))notify("请使用桌面版 Chrome 或 Edge 打开此页面，浏览器需要支持 Web Serial",true);
refreshButtons();draw();


$("plotMotor").onchange=()=>{
 const motor=$("plotMotor").value,options=$("plotSignal").options;
 options[0].text=motor==="line"?"转向":"速度";
 options[1].disabled=motor==="line";options[2].disabled=motor==="dm";
 if($("plotSignal").selectedOptions[0].disabled)$("plotSignal").value=motor==="line"?"error":"speed";
 draw();
};
$("plotSignal").onchange=draw;
