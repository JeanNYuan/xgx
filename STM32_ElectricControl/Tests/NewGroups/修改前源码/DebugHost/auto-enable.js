(function(){
"use strict";
let generation=0,working=0;
function cancel(){generation++;}
function ticket(){const token=generation;return()=>{if(token!==generation)throw Error("运动准备已取消，未发送目标");if(!fresh())throw Error("设备反馈已断开，未发送目标");if(snapshot.latched)throw Error("全部失能已锁存，请复位后再操作");};}
async function waitFor(predicate,check,message){
 const end=performance.now()+2200;
 for(;;){check();if(predicate())return;if(performance.now()>=end)throw Error(message);await new Promise(r=>setTimeout(r,20));}
}
function dmFresh(){return !!fresh()&&snapshot.dm.online&&snapshot.dm.age+Math.max(0,performance.now()-lastTelemetry)<500;}
function servoReady(){const s=servoSnapshot?.items.find(x=>x.id===7);return s&&servoControlReady(s)&&servoFieldFresh(s,3,s.loadAge)&&servoFieldFresh(s,4,s.modeAge)?s:null;}
async function dm(sender,check){
 check();if(!dmFresh())throw Error("DM4310反馈过期或离线，未发送目标");
 if(![0,1].includes(snapshot.dm.state))throw Error("DM4310处于故障状态，请先处理故障");
 if(dmZeroSnapshot?.state===1)throw Error("云台正在设置零点，请等待回读完成");
 if(snapshot.dm.state===1)return;
 const before=snapshot;notify("正在自动使能DM4310，等待新的使能反馈…");log("运动前自动使能DM4310");
 await sender(5,{});check();
 await waitFor(()=>snapshot!==before&&dmFresh()&&snapshot.dm.state===1,check,"DM4310使能反馈超时，未发送运动目标");
}
async function servo(sender,check){
 check();const s=servoReady();if(!s)throw Error("7号转盘状态过期或离线，未发送角度目标");
 if(s.mode!==0)throw Error("7号转盘未处于位置模式，请先设为位置模式");
 if(s.loaded===1)return;
 const before=servoSnapshot;notify("正在自动使能7号转盘，等待新的力矩反馈…");log("运动前自动使能7号转盘");
 await sender(21,{address:7});check();
 await waitFor(()=>{const next=servoReady();return servoSnapshot!==before&&next?.mode===0&&next.loaded===1;},check,"7号转盘使能反馈超时，未发送角度目标");
}
async function prepare(kind,sender=send,external=()=>{}){
 const local=ticket(),check=()=>{local();external();};working++;
 try{check();await (kind==="dm"?dm:servo)(sender,check);check();}
 finally{working--;}
}
async function group(steps,sender,check){
 const needed=new Set(steps.map(s=>s.type));
 if(!needed.has(2)&&!needed.has(6)&&!needed.has(3))return;
 check();await sender(11,{});check();
 if(needed.has(2)||needed.has(6))await prepare("dm",sender,check);
 if(needed.has(3))await prepare("servo",sender,check);
 check();
}
window.XgxAutoEnable={cancel,ticket,prepare,group,active:()=>working>0};
})();
