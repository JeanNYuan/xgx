(function(){
"use strict";
let waiting=null,timer=null,heartbeatBusy=false;
const names=["手动调试","仅循迹","视觉自动流程","动作组 / 任务","单独视觉对准"];
const stages=["待命","等待视觉与开机姿态","固定直行接近物块","物块对准","抓取并移至托盘上方","巡迹找红环","红环对准","物块已放下，保持停车","从托盘取回并放到红环"];
const valid=()=>!!fresh()&&!!controlSnapshot&&performance.now()-lastControlMs<1200;
function reset(){clearTimeout(timer);timer=null;waiting=null;heartbeatBusy=false;}
function render(){
 const live=valid(),s=controlSnapshot,locked=!!snapshot?.latched;
 for(const [id,m]of [["controlManual",0],["controlLine",1],["controlAuto",2],["controlRoute",4]]){
  const b=document.getElementById(id);b.disabled=!live||locked||!!waiting||(m===4&&!s?.routeSupported)||(m===2&&!!window.XgxPolarAlign?.supported())||(m!==0&&(actionBusy||!!window.XgxGroups?.locked()));b.classList.toggle("active",live&&s.mode===(m===4?2:m)&&(m===4?s.originalRoute:m===2?!s.originalRoute:true));
 }
 text("controlCurrent",live?(names[s.mode]??s.mode):"等待支持模式切换的新固件");
 if(live)text("mode",locked?"已锁存失能":names[s.mode]??s.mode);
 text("controlStage",live?(s.mode===2?(s.originalRoute?(["待命","等待5秒和视觉就绪","120直行，等待第二物块","第二物块停车对准","对准后停车5秒","360巡线找红环","红环停车对准","原始流程完成，保持停车"][s.stage]||"未知流程阶段"):(stages[s.stage]||"未知流程阶段"))+(!s.originalRoute&&[1,4,8].includes(s.stage)&&s.step?" · 第"+s.step+"/"+s.steps+"步":"")+(!s.originalRoute&&s.cycle===5?" · 开机：夹爪张开 / 云台−1.63 rad":!s.originalRoute&&s.cycle===6?" · 等待标定托盘下降高度，保持夹紧与停车":"")+(s.wait?" · 动作间隔剩余"+(s.wait/1000).toFixed(1)+"秒":""):s.mode===3?"动作组执行中；完成后保持停车":"自动流程已退出，不会计时恢复")+(s.reason===1?" · 上位机心跳超时，已退回手动":s.reason===2?" · 已由任务接管":s.reason===3?" · 物块视觉断流，已退回手动":s.reason===4?" · 循迹视觉断流，已退回手动":s.reason===5?" · 无法开始机构动作，请检查反馈/存盘状态":s.reason>=50?" · 机构故障"+(s.reason-50)+"，已停止；查看pickup_cycle":""):"上电自动流程由robot_config.h配置；切换模式会先停车。");
 if(live&&s.mode===2){
  document.getElementById("agLinePause").disabled=locked||!!waiting;
  for(const id of ["axisEnable","moveAxis","dmEnable","moveDm","servoEnable","servoMove","servoMinus","servoPlus","gripClose","gripOpen","gripApply","startVision","applyAccel"])document.getElementById(id).disabled=true;
  for(const b of document.querySelectorAll('[data-drive]'))b.disabled=true;
 }
}
async function select(mode){
 if(!valid()||waiting)return;
 if(mode!==0&&(actionBusy||window.XgxGroups?.locked())){notify("请先返回手动，等待动作组停止后再启动其他模式",true);return;}
 let request=null;
 try{
  const speed=(mode===0||mode===4)?120:mode===1?number("agLineSpeed"):number("controlApproach"),cruise=mode===2?number("controlCruise"):360;
  if(mode!==0&&(speed<=0||cruise<=0))throw Error("运行速度必须大于0");
  window.XgxAutoEnable?.cancel();window.XgxGroups?.interrupt();cancelDrive(false);
  request={mode:mode===4?2:mode,revision:controlSnapshot.revision,accepted:false};waiting=request;refreshButtons();
  await send(32,{controlMode:mode,controlSpeed:speed,controlCruise:cruise});
  if(waiting!==request)return;request.accepted=true;
  notify(mode===4?"原始10号流程已启动：等5秒→120直行→第二块对准→停5秒→360巡线→红环对准停车":mode===0?"停车和手动接管指令已接受，等待模式回读":mode===1?"仅循迹指令已接受，不进入物块/红环流程":"视觉自动流程已启动：开机云台−1.63 / 张爪→对准中间物块→抓起→抬升2000→转向托盘−4.2 / 伸长轴−2100→保持夹紧停车，等待托盘高度标定；每步间隔2秒");
  receive();if(waiting)timer=setTimeout(()=>{waiting=null;notify("模式回读未确认，请检查连接和设备状态",true);refreshButtons();},2500);
 }catch(e){if(request&&waiting!==request)return;reset();notify(e.message,true);refreshButtons();}
}
function receive(){
 if(waiting?.accepted&&controlSnapshot.revision!==waiting.revision&&controlSnapshot.mode===waiting.mode){const m=waiting.mode;reset();notify("设备已确认："+names[m]+(m===0?"；不会自动恢复运动":""));}
 render();
}
document.getElementById("controlManual").onclick=()=>select(0);
document.getElementById("controlLine").onclick=()=>select(1);
document.getElementById("controlAuto").onclick=()=>select(2);
document.getElementById("controlRoute").onclick=()=>select(4);
setInterval(async()=>{
 if(!valid()||controlSnapshot.mode!==2||heartbeatBusy||pending.size)return;
 heartbeatBusy=true;try{await send(32,{controlMode:3});}catch(e){log("自动流程心跳："+e.message);}finally{heartbeatBusy=false;}
},500);
window.XgxControl={render,receive,reset,async beforeDisconnect(){if(valid())try{await Promise.race([send(32,{controlMode:0}),new Promise(r=>setTimeout(r,350))]);}catch(e){log(e.message);}}};
render();
})();
