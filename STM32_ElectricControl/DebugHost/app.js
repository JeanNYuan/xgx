"use strict";
const $=id=>document.getElementById(id),P=RobotProtocol,D=DebugDefaults;
let port=null,reader=null,writer=null,readTask=null,closing=false,connecting=false;
let snapshot=null,lastTelemetry=0,crcErrors=0,records=[],logs=[],sequence=crypto.getRandomValues(new Uint32Array(1))[0];
let driveTimer=null,driveToken=0,activeDrive=null;
const ACK_TIMEOUT_MS=2000,ACK_RETRY_MS=150,MAX_ACK_RETRIES=2,DRIVE_REFRESH_MS=100;
let actionBusy=false,ackRetries=0;
let serialRxBytes=0,serialFrames=0;
let deviceConfig=null,deviceConfigMs=0;
let servoSnapshot=null,lastServoMs=0;
let gripperSnapshot=null,lastGripperMs=0;
let dmZeroSnapshot=null,lastDmZeroMs=0;
let controlSnapshot=null,lastControlMs=0;
let poseSnapshot=null,lastPoseMs=0;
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
const pending=new Map(),canvas=$("chart");
const labels={0:"握手",1:"龙门架使能",2:"龙门架失能",3:"相对定位",4:"绝对定位",5:"云台使能",6:"云台位置速度",7:"云台失能",8:"全部失能",9:"底盘速度",10:"底盘停车",11:"手动控制",12:"视觉循迹",13:"PID 参数",14:"物块对位",15:"退出物块",16:"横移校准",17:"云台使能 ID",18:"龙门架增量点动",19:"直行与缓启动",20:"舵机角度",21:"舵机使能",22:"舵机卸力",23:"舵机停止",24:"舵机读取",25:"舵机位置模式",26:"循迹/动作组控制",27:"动作组参数",28:"模拟视觉",29:"SG90夹爪",30:"云台设置当前位置为零点",31:"云台加速度",32:"控制模式",33:"世界角度目标",34:"世界角度标定",35:"直线轴标定",36:"视觉对准调试"};
const results={"0":"空闲","1":"已发送","2":"电机 ACK","-1":"参数错误","-2":"无状态","-3":"未就绪","-4":"发送失败","-5":"应答超时","-6":"电机拒绝"};
const stateLabels={0:"失能",1:"使能",8:"过压",9:"欠压",10:"过流",11:"MOS 过温",12:"电机过温",13:"通信丢失",14:"过载"};
function text(id,value){$(id).textContent=value;}
function noticeExpanded(expanded){
 const panel=$("noticePanel"),button=$("noticeToggle");
 panel.classList.toggle("collapsed",!expanded);button.textContent=expanded?"收起":"展开";button.setAttribute("aria-expanded",String(expanded));
}
$("noticeToggle").onclick=()=>noticeExpanded($("noticePanel").classList.contains("collapsed"));
function notify(message,bad=false){
 text("notice",message);$("notice").classList.toggle("error",bad);$("noticePanel").classList.toggle("has-error",bad);
 text("noticeTitle",bad?"操作报错":"调试提示");
 if(bad)noticeExpanded(true);
}
function log(message){logs.push(new Date().toLocaleTimeString()+"  "+message);if(logs.length>200)logs.shift();text("log",logs.join("\n"));$("log").scrollTop=$("log").scrollHeight;}
function fresh(){return writer&&snapshot&&performance.now()-lastTelemetry<1200;}
function manualReady(){return fresh()&&!snapshot.latched&&!snapshot.vision&&!snapshot.block&&!window.XgxGroups?.locked();}
function number(id){const input=$(id);if(!input.checkValidity()||input.value.trim()==="")throw Error("请检查参数 "+id);return Number(input.value);}
function selectedServo(){return servoSnapshot?.items.find(s=>s.id===Number($("servoId").value));}
function servoPacketFresh(){return !!fresh()&&!!servoSnapshot&&performance.now()-lastServoMs<1200;}
function servoFieldFresh(s,bit,age){return servoPacketFresh()&&s&&!!(s.valid&(1<<bit))&&age+Math.max(0,performance.now()-lastServoMs)<1500;}
function servoControlReady(s){return servoFieldFresh(s,0,s?.age)&&servoFieldFresh(s,1,s?.voltageAge);}
function servoBlockReason(s){
 if(!servoPacketFresh())return "等待新鲜状态包：请检查固件是否运行、USART1连接和舵机串口。";
 if(snapshot?.latched)return "全部失能已锁存：复位F407后才能恢复控制。";
 if(!servoFieldFresh(s,0,s?.age))return "当前位置反馈已过期：检查舵机ID、TTL跳帽与串口接线。";
 if(!servoFieldFresh(s,1,s?.voltageAge))return "电压反馈已过期：等待电压回读后才能使能或运动。";
 if(actionBusy)return "上一条命令正在等待固件应答。";
 if(!servoFieldFresh(s,4,s?.modeAge))return "等待模式回读。";
 if(s.mode!==0)return "当前是电机模式：先点“设为位置模式”，等反馈更新。";
 if(!servoFieldFresh(s,3,s?.loadAge))return "等待力矩状态回读。";
 if(s.loaded!==1)return "当前卸力：发送角度或点动时会先自动使能，确认新反馈后再运动。";
 return "已就绪：可以发送角度命令。首次用当前位置±5°测试。";
}
function refreshServoButtons(){
 const s=selectedServo(),available=servoPacketFresh()&&!snapshot?.latched&&!actionBusy;
 for(const id of ["servoRead","servoStop","servoUnload"])$(id).disabled=!available;
 for(const id of ["servoEnable","servoMode"])$(id).disabled=!available||!servoControlReady(s);
 const movable=available&&servoControlReady(s)&&servoFieldFresh(s,3,s?.loadAge)&&servoFieldFresh(s,4,s?.modeAge)&&s.mode===0;
 for(const id of ["servoMove","servoMinus","servoPlus"])$(id).disabled=!movable;
 $("servoCopy").disabled=!servoPacketFresh()||!servoFieldFresh(s,0,s?.age);
 const reason=servoBlockReason(s);text("servoControlStatus",reason);
 const voltageWarning=servoFieldFresh(s,1,s?.voltageAge)&&(s.voltage<6000||s.voltage>8400);
 text("servoVoltageWarning",voltageWarning?"电压提示：ID"+s.id+"回读 "+(s.voltage/1000).toFixed(2)+" V，超出7号HX-06L标称6～8.4 V。当前版本仅提示，不因这项回读禁用控制；请按实际型号核对供电，舵机自身保护参数保持不变。":"");
 $("servoVoltageWarning").hidden=!voltageWarning;
 $("servoControlStatus").className="servo-control-status "+(movable?"ready":"blocked");
 for(const id of ["servoEnable","servoMode","servoMove","servoMinus","servoPlus"])$(id).title=$(id).disabled?reason:"";
}
function renderServos(){
 for(const id of [7]){
  const s=servoSnapshot?.items.find(s=>s.id===id),live=servoFieldFresh(s,0,s?.age);
  text("servo"+id+"Online",live?"在线":"未收到有效位置");
  text("servo"+id+"Position",live?(s.position*0.24).toFixed(2)+"° · "+s.position:"—");
  text("servo"+id+"Voltage",servoFieldFresh(s,1,s?.voltageAge)?(s.voltage/1000).toFixed(2)+" V":"—");
  text("servo"+id+"Temp",servoFieldFresh(s,2,s?.tempAge)?s.temperature+" ℃":"—");
  text("servo"+id+"Load",servoFieldFresh(s,3,s?.loadAge)?s.loaded?"使能":"卸力":"待回读");
  text("servo"+id+"Mode",servoFieldFresh(s,4,s?.modeAge)?s.mode?"电机模式":"位置模式":"待回读");
 }
 const s=selectedServo();
 if(!servoPacketFresh()){text("servoDiagnostic","等待舵机状态包；请烧录含舵机支持的新固件并运行。");return;}
 const result={0:"空闲",1:"命令排队",2:"串口已发送（看实际反馈确认）","-4":"串口发送失败","-7":"位置/电压反馈过期，已取消命令","-9":"未使能或模式不符，已取消命令"};
 text("servoDiagnostic",s?("ID "+s.id+" · "+(result[s.result]??s.result)+" · TX "+s.tx+" / RX "+s.received+" · 查询超时 "+s.timeouts+" · 坏帧 "+s.bad+" · 串口错误 "+s.rxErrors+"/"+s.txErrors):"请选择舵机");
}
function refreshButtons(){
 refreshServoButtons();
 const live=!!fresh(),manual=!!manualReady(),locked=!!snapshot?.latched;
 for(const el of document.querySelectorAll("[data-drive],#stop,#axisEnable,#axisDisable,#moveAxis,#dmEnable,#dmDisable,#moveDm"))el.disabled=!manual;
 const controllable=live&&!locked;
 for(const id of ["axisEnable","axisDisable","moveAxis","dmEnable","dmDisable","moveDm","applyDmRoute"])$(id).disabled=!controllable||actionBusy;
 $("applyAccel").disabled=!controllable||actionBusy||!!pendingAcceleration;
 $("readAccel").disabled=!live||!!pendingAcceleration;
 for(const id of ["manual","readGains","setGains","startVision"])$(id).disabled=!live||locked||(id!=="manual"&&![2,3].includes(snapshot?.firmware));
 $("copyPosition").disabled=!live||!snapshot?.dm.online;
 $("startVision").disabled=!live||locked||![2,3].includes(snapshot?.firmware)||snapshot?.vision||snapshot?.blockOnly;
 $("emergency").disabled=!writer||locked;
 $("connect").disabled=!!port||connecting;$("disconnect").disabled=!port;
 window.XgxGripper?.render();
 window.XgxDmZero?.render();
 if(window.XgxAutoEnable?.active()&&fresh()&&!snapshot?.latched){$("dmDisable").disabled=false;$("servoUnload").disabled=false;}
 window.XgxGroups?.render();
 window.XgxControl?.render();
 window.XgxCoordinates?.render();
 if(dmZeroSnapshot?.safetyFault)for(const id of ["dmEnable","moveDm","applyDmRoute","dmSetZero"])if(document.getElementById(id))document.getElementById(id).disabled=true;
}
function finishPending(seq,error){const item=pending.get(seq);if(!item)return;clearTimeout(item.timer);clearTimeout(item.retryTimer);pending.delete(seq);if(error)item.reject(error);else item.resolve();}
function rejectPending(reason){for(const seq of [...pending.keys()])finishPending(seq,Error(reason));}
async function send(action,args={}){
 if(!writer||((action!==8&&action!==0)&&!fresh()))throw Error("设备反馈未就绪，请检查固件和串口");
 const seq=sequence=(sequence+1)>>>0,bytes=(action<=25||action===29||action===30||action===32||action===33||action===34||action===35)?P.command(seq,action,args):P.frame(16,seq,args),serialWriter=writer;
 const ack=new Promise((resolve,reject)=>{
  const timer=setTimeout(()=>{
   const detail=serialRxBytes===0?"电脑未收到串口数据，请核对 USB-TTL 的 RXD→PB6":serialFrames===0?"收到串口字节，但未识别到有效协议帧，请查看最近接收和 CRC 错误":"请核对 MCU 应答及串口错误计数";
   finishPending(seq,Error(labels[action]+"应答超时："+detail));
  },ACK_TIMEOUT_MS);
  pending.set(seq,{resolve,reject,timer,action,started:performance.now(),retries:0,retryTimer:null,quiet:(action>=26&&action<=28)||(action===32&&args.controlMode===3)||(action===36&&args[1]===4)});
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
 if(action!==9&&!(action===32&&args.controlMode===3)&&(action<26||action===29||action===30||action===32||action===33||action===34||action===35))log("发送 "+labels[action]+" #"+seq);
 return ack;
}
async function act(action,args={}){
 const interrupt=[7,8,10,11,22,23].includes(action);
 if(interrupt)window.XgxAutoEnable?.cancel();
 if(interrupt)window.XgxGroups?.interrupt();
 else if(window.XgxGroups?.locked()){notify("动作组正在下发或执行，请先停止动作组",true);return false;}
 const check=[6,20,33].includes(action)?(window.XgxAutoEnable?.ticket()??(()=>{})):(()=>{});
 const exclusive=!interrupt;
 if(exclusive&&actionBusy){notify("上一条机构命令正在等待应答，请稍候",true);return;}
 if(exclusive){actionBusy=true;refreshButtons();}
 try{
  if(action===6&&!P.dmPositionAllowed(args.position))throw Error("DM目标必须在−12.5～12.5 rad；未发送使能或运动指令");
  if(action===33){if(!poseSnapshot||performance.now()-lastPoseMs>=1500)throw Error("坐标参数回读过期");P.worldToPosition(args.position,poseSnapshot);}
  if([1,2,3,4,5,6,7,16,17,18,19,20,21,22,23,25,29,30,33,34].includes(action)){
   cancelDrive(true);
   await send(11); // Explicitly stop either vision controller before mechanisms.
   check();
  }
  if([3,4,18].includes(action)){
   const axis=snapshot.motors[args.address-1];
   if(!axis?.online||axis.age>1200)throw Error("该轴状态过期或离线，请检查 CAN1");
   if(!(axis.flags&1)||(axis.flags&12))throw Error("该轴未使能或堵转：先使能并等待反馈");
  }
  if(action===6||action===33)await window.XgxAutoEnable?.prepare("dm",send,check);
  if(action===20)await window.XgxAutoEnable?.prepare("servo",send,check);
  check();
  if((action===6||action===33)&&(!snapshot.dm.online||snapshot.dm.state!==1))throw Error("DM4310 尚未反馈使能，未发送目标");
  await send(action,args);
  notify(action===8?"已锁存全部失能，复位 F407 后恢复控制":labels[action]+"已由固件接受，执行结果请看电机反馈");
  return true;
 }
 catch(error){notify(error.message,true);log(error.message);return false;}
 finally{if(exclusive){actionBusy=false;refreshButtons();}}
}
function received(frame){
 serialFrames++;text("serialFrames",serialFrames);
 if(frame.kind===40){try{poseSnapshot=P.poseTelemetry(frame.payload);lastPoseMs=performance.now();window.XgxCoordinates?.receive();refreshButtons();}catch(e){log(e.message);}return;}
 if(frame.kind===39){try{controlSnapshot=P.controlTelemetry(frame.payload);lastControlMs=performance.now();window.XgxControl?.receive();refreshButtons();}catch(e){log(e.message);}return;}
 if(frame.kind===41){try{window.XgxPolarAlign?.receive(frame.payload);}catch(e){log(e.message);}return;}
 if(frame.kind===37){try{const previousSafetyCount=dmZeroSnapshot?.safetyCount;dmZeroSnapshot=P.dmZeroTelemetry(frame.payload);lastDmZeroMs=performance.now();
 if(dmZeroSnapshot.safetyFault&&dmZeroSnapshot.safetyCount!==previousSafetyCount){const why=["","反馈位置无效或超出当前±12.5rad编码范围","实际运动方向反了","越过本次运动范围","运动中反馈中断","反馈角度跳变/绕圈","运动中电机失能或故障"][dmZeroSnapshot.safetyFault]||"未知保护";notify("云台保护已锁存："+why+"；检查线路和实际位置后复位。",true);}
 window.XgxDmZero?.receive();refreshButtons();}catch(e){log(e.message);}return;}
 if(frame.kind===36){try{gripperSnapshot=P.gripperTelemetry(frame.payload);lastGripperMs=performance.now();deviceStore.gripper(gripperSnapshot,lastGripperMs);window.XgxGripper?.render();refreshButtons();}catch(e){log(e.message);}return;}
 if(frame.kind===42){try{window.XgxVisionMonitor?.receiveLine(frame.payload);}catch(e){log(e.message);}return;}
 if(frame.kind===35){try{window.XgxGroups?.receive(frame.payload);}catch(e){log(e.message);}try{window.XgxVisionMonitor?.receive(frame.payload);}catch(e){log(e.message);}return;}
 if(frame.kind===34){try{servoSnapshot=P.servoTelemetry(frame.payload);lastServoMs=performance.now();deviceStore.servos(servoSnapshot,lastServoMs);renderServos();refreshButtons();}catch(e){log(e.message);}return;}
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
  if(result===1){finishPending(frame.seq);if(item.action!==9&&!item.quiet)log("固件接受 "+labels[item.action]);}
  else if([33,34,35].includes(item.action))finishPending(frame.seq,Error(({"-1":"目标越界或标定参数无效","-3":"全部失能已锁存","-4":"设备反馈过期","-12":"请先失能云台再修改角度基准","-13":"请等待电机停稳","-14":"设零正在等待确认","-30":"请先停止动作组"})[result]??("坐标命令被拒绝："+result)));
  else if(item.action===36)finishPending(frame.seq,Error(({"-1":"视觉增益、步长或颜色参数无效","-3":"全部失能已锁存，请复位","-4":"DM/5/6号反馈过期、未使能或云台位置越界","-13":"请先等待云台、5号和6号停稳，再启动视觉微调","-21":"视觉微调参数未配置","-22":"视觉微调已停止","-30":"请先停车切到手动，停止当前动作再操作"})[result]??("视觉调试被拒绝："+result)));
  else if(item.action===32)finishPending(frame.seq,Error(({"-1":"模式/速度参数无效，或固件未更新","-3":"全部失能已锁存，请复位","-22":"当前没有视觉自动流程","-23":"底盘电机尚未就绪","-30":"请先返回手动并等待动作组停止","-31":"当前为独立视觉调试固件，不执行整车自动流程"})[result]??("模式切换被拒绝："+result)));
  else if(item.action===30)finishPending(frame.seq,Error(({"-3":"全部失能已锁存","-4":"云台反馈过期或CAN发送失败","-12":"请先失能DM4310并等待失能反馈","-13":"云台尚未停稳","-14":"零点设置正在等待回读"})[result]??("零点指令被拒绝："+result)));
  else if(item.action===29)finishPending(frame.seq,Error(({"-1":"夹爪参数无效","-3":"全部失能已锁存","-10":"PWM控制器未就绪或故障"})[result]??("夹爪命令被拒绝："+result)));
  else if(item.action>=26)finishPending(frame.seq,Error(({"-1":"参数无效或固件版本过旧","-21":"当前动作组未完整下发","-22":"当前状态不接受此操作","-23":"所需电机离线、未使能或堵转","-24":"动作组运行参数不完整","-30":"动作组运行或停止中，请稍候"})[result]??("固件拒绝："+result)));
  else finishPending(frame.seq,Error(labels[item.action]+(result===-2?"：命令槽忙":result===-3?"：被失能请求取消":result===-4?"：龙门架反馈离线或过期":result===-5?"：龙门架未使能或堵转":result===-7?"：舵机位置/电压反馈过期，请检查接线和TTL跳帽":result===-8?"：旧固件电压门槛拦截，请烧录本次更新的舵机固件":result===-9?"：舵机未反馈使能或未处于位置模式":result===-6?"：底盘参数无效或解算轮速超出Emm协议3000 RPM，已停车，未降低速度执行":"：固件拒绝，请检查控制模式、使能及参数")));
 }else if(frame.kind===32){
  try{
   const next=P.telemetry(frame.payload);
   if(snapshot&&next.time<snapshot.time&&snapshot.time-next.time<0xf0000000){cancelDrive(false);window.XgxGroups?.reset();rejectPending("设备已复位");cancelAcceleration("设备已复位，加速度恢复600，请重新读取");records=[];deviceStore.clear();deviceConfig=null;servoSnapshot=null;lastServoMs=0;gripperSnapshot=null;lastGripperMs=0;dmZeroSnapshot=null;lastDmZeroMs=0;window.XgxDmZero?.reset();window.XgxAutoEnable?.cancel();poseSnapshot=null;lastPoseMs=0;window.XgxCoordinates?.reset();controlSnapshot=null;lastControlMs=0;window.XgxControl?.reset();window.XgxPolarAlign?.reset();window.XgxVisionMonitor?.reset();log("检测到 F407 复位，缓启动加速度恢复源码默认值");}
   snapshot=next;lastTelemetry=performance.now();window.XgxVisionMonitor?.base(next);deviceStore.telemetry(next,lastTelemetry);records.push({...next,hostTime:lastTelemetry});if(records.length>6000)records.shift();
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
  window.XgxGroups?.reset();snapshot=null;deviceConfig=null;servoSnapshot=null;lastServoMs=0;gripperSnapshot=null;lastGripperMs=0;dmZeroSnapshot=null;lastDmZeroMs=0;window.XgxDmZero?.reset();window.XgxAutoEnable?.cancel();poseSnapshot=null;lastPoseMs=0;window.XgxCoordinates?.reset();controlSnapshot=null;lastControlMs=0;window.XgxControl?.reset();window.XgxPolarAlign?.reset();window.XgxVisionMonitor?.reset();records=[];deviceStore.clear();lastTelemetry=0;parser.buffer=new Uint8Array();closing=false;
  serialRxBytes=0;serialFrames=0;crcErrors=0;ackRetries=0;
  for(const id of ["serialRxBytes","serialFrames","crcErrors","ackRetries"])text(id,0);
  text("rawRx","—");text("ackLatency","—");
  log("串口已打开，115200 8N1");notify("等待设备状态；统一调试推荐烧录最新ROBOT_MISSION并运行。");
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
 if(closing)return;closing=true;window.XgxAutoEnable?.cancel();
 await window.XgxControl?.beforeDisconnect();
 await window.XgxGroups?.beforeDisconnect();
 cancelDrive(false);rejectPending("串口已断开");cancelAcceleration("串口已断开，重新连接后读取设备值");deviceConfig=null;servoSnapshot=null;lastServoMs=0;gripperSnapshot=null;lastGripperMs=0;dmZeroSnapshot=null;lastDmZeroMs=0;window.XgxDmZero?.reset();window.XgxAutoEnable?.cancel();poseSnapshot=null;lastPoseMs=0;window.XgxCoordinates?.reset();controlSnapshot=null;lastControlMs=0;window.XgxControl?.reset();window.XgxPolarAlign?.reset();window.XgxVisionMonitor?.reset();
 try{
  if(reader)await reader.cancel();
  if(readTask)await readTask;
  if(writer){writer.releaseLock();writer=null;}
  if(port)await port.close();
 }catch(error){log("关闭串口 "+error.message);}
 finally{port=null;writer=null;readTask=null;snapshot=null;lastTelemetry=0;closing=false;window.XgxGroups?.reset();refreshButtons();render();log("串口已断开");}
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
 renderDeviceCards();
 renderServos();
 showAcceleration();
 $("linkDot").classList.toggle("online",live);
 text("connection",port?(live?"已连接 · 115200":"串口已打开 · 等待反馈"):"串口未连接");
 if(!snapshot){
 for(const id of ["firmware","mode","uptime","dmFeedback","dmVelocity","dmTorque","dmTemperature","dmId","lineError","lineSteer","lineFrames"])text(id,"—");
 text("freshness",!port?"等待设备":serialRxBytes?"已收 "+serialRxBytes+" 字节 · 等待有效状态":"尚未收到串口数据");text("dmState","离线");
 for(const row of document.querySelectorAll("#motorRows tr"))for(let i=1;i<row.children.length;i++){row.children[i].textContent="—";row.children[i].className="off";}
 return;
}
 text("firmware",window.XgxPolarAlign?.supported()?"ROBOT_VISION_DEBUG":snapshot.firmware===3?"ROBOT_MISSION":snapshot.firmware===2?"ZDT42_VISION":"ROBOT_CAN");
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
 text("dmTemperature",live&&dm.online?dm.mos+" / "+dm.rotor+" °C":"—");text("dmId",live&&dm.online?"0x"+dm.feedback.toString(16).toUpperCase():"—");
 text("dmAge",dm.age+" ms · 发送错误 "+dm.errors);
 for(const key of ["serialErrors","dropped","canErrors","badReplies"])text(key,snapshot[key]);
 text("lineError",snapshot.line.error);text("lineSteer",snapshot.line.steer);text("lineFrames",snapshot.line.frames);
}
function configurePlotSignal(preferred){
 const id=$("plotMotor").value;
 const signals=id==="line"?[["steer","转向","steer"],["error","偏差","px"]]:DeviceMonitor.devices.find(d=>d.id===id).signals;
 const old=preferred||$("plotSignal").value;$("plotSignal").innerHTML="";
 for(const [key,label] of signals){const option=document.createElement("option");option.value=key;option.textContent=label;$("plotSignal").appendChild(option);}
 $("plotSignal").value=signals.some(s=>s[0]===old)?old:signals[0][0];draw();
}
function draw(){
 const id=$("plotMotor").value,key=$("plotSignal").value,now=performance.now();
 let data,value,unit;
 if(id==="line"){
  data=records.filter(r=>now-r.hostTime<=30000).map(r=>({time:r.hostTime,value:r.line[key]??null}));
  value=fresh()?snapshot?.line[key]:null;unit=key==="error"?"px":"steer";
 }else{
  const spec=DeviceMonitor.devices.find(d=>d.id===id);
  data=deviceStore.series(id,key,now);value=deviceStore.view(id,now,!!writer).values[key];unit=spec.signals.find(s=>s[0]===key)?.[2]??"";
 }
 paintFeedback(canvas,data,now);
 text("plotValue",Number.isFinite(value)?value.toFixed(2):"—");text("plotUnit",unit);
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
const axisDrafts=D.axisDrafts();let editingAxis=5;
function storeAxisDraft(){axisDrafts[editingAxis]={pulses:$("pulses").value,rpm:$("axisSpeed").value,acc:$("acc").value,mode:$("positionMode").value};}
function fillAxisDraft(id){editingAxis=id;const v=axisDrafts[id];$("axis").value=String(id);$("pulses").value=v.pulses;$("axisSpeed").value=v.rpm;$("acc").value=v.acc;$("positionMode").value=v.mode;}
$("axis").onchange=()=>{storeAxisDraft();fillAxisDraft(Number($("axis").value));};
fillAxisDraft(5);
$("copyPosition").onclick=()=>{$("dmPosition").value=snapshot.dm.position.toFixed(3);};
function servoArgs(){return {address:number("servoId")};}
function servoMoveArgs(angle){
 if(!Number.isFinite(angle)||angle<0||angle>240)throw Error("目标角度范围0～240°");
 const durationMs=number("servoTime");if(!Number.isInteger(durationMs)||durationMs<0||durationMs>30000)throw Error("运行时间范围0～30000ms");
 return {...servoArgs(),servoPosition:Math.round(angle/0.24),durationMs};
}
bind("servoEnable",21,servoArgs);bind("servoUnload",22,servoArgs);bind("servoStop",23,servoArgs);bind("servoRead",24,servoArgs);bind("servoMode",25,servoArgs);
bind("servoMove",20,()=>servoMoveArgs(number("servoAngle")));
$("servoCopy").onclick=()=>{const s=selectedServo();if(!servoFieldFresh(s,0,s?.age))return;$("servoAngle").value=(s.position*0.24).toFixed(2);};
for(const [id,delta] of [["servoMinus",-5],["servoPlus",5]])$(id).onclick=()=>{try{const s=selectedServo();if(!servoFieldFresh(s,0,s?.age))throw Error("当前位置反馈过期");const angle=s.position*0.24+delta,args=servoMoveArgs(angle);$("servoAngle").value=(args.servoPosition*0.24).toFixed(2);void act(20,args);}catch(e){notify(e.message,true);}};
$("servoId").onchange=()=>{renderServos();refreshButtons();};
$("startVision").onclick=()=>window.XgxGroups&&snapshot?.firmware===3?window.XgxGroups.startLine():act(12);
$("readGains").onclick=()=>{if(snapshot)for(const key of ["kp","ki","kd"])$(key).value=snapshot.line[key];};
bind("setGains",13,()=>({vx:number("kp"),vy:number("ki"),omega:number("kd")}));
$("clear").onclick=()=>{logs=[];text("log","");};
$("export").onclick=()=>{
 const csv=deviceStore.csv();
 if(!csv){notify("当前没有反馈可导出",true);return;}
 const url=URL.createObjectURL(new Blob(["\uFEFF"+csv],{type:"text/csv;charset=utf-8"})),a=document.createElement("a");a.href=url;a.download="xgx-feedback-"+new Date().toISOString().replace(/[:.]/g,"-")+".csv";a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};
for(let n=1;n<=6;n++){const tr=document.createElement("tr");tr.id="motor"+n;for(let i=0;i<9;i++){const td=document.createElement("td");td.textContent=i===0?n:"—";tr.appendChild(td);}$("motorRows").appendChild(tr);}
setInterval(()=>{if(!fresh()&&activeDrive)cancelDrive(true);render();refreshButtons();draw();},250);
if(!("serial" in navigator))notify("请使用桌面版 Chrome 或 Edge 打开此页面，浏览器需要支持 Web Serial",true);
refreshButtons();draw();


$("plotMotor").onchange=()=>configurePlotSignal();
$("plotSignal").onchange=draw;

