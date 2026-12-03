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
 check();if(dmZeroSnapshot?.safetyFault)throw Error("云台安全保护已锁存，请先检查线路和位置后复位，禁止自动重使能");if(!dmFresh())throw Error("DM4310反馈过期或离线，未发送目标");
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
function axisStatus(address){
 const axis=snapshot.motors?.[address-1];
 if(!axis||!axis.online||axis.age+Math.max(0,performance.now()-lastTelemetry)>=1200)throw Error(address+"号龙门架无新反馈，请检查CAN1，未运行动作组");
 if(axis.flags&12)throw Error(address+"号龙门架反馈堵转，请处理故障，未运行动作组");
 return axis;
}
async function axis(address,sender,check){
 check();if(axisStatus(address).flags&1)return;
 const before=snapshot;notify("正在自动使能"+address+"号龙门架，等待新的反馈…");log("动作组运动前自动使能"+address+"号龙门架");
 await sender(1,{address});check();
 await waitFor(()=>snapshot!==before&&!!(axisStatus(address).flags&1),check,address+"号龙门架使能反馈超时，未运行动作组");
}
async function group(steps,sender,external){
 const local=ticket(),check=()=>{local();external();};
 const axes=[...new Set(steps.filter(s=>[1,7].includes(s.type)).map(s=>s.device))].sort();
 if(axes.some(a=>a!==5&&a!==6))throw Error("动作组龙门架地址必须为5或6");
 const needed=new Set(steps.map(s=>s.type));
 if(!axes.length&&!needed.has(2)&&!needed.has(6)&&!needed.has(3))return;
 check();
 // Check every required axis before enabling any of them; never turn a stale flag into online.
 for(const address of axes)axisStatus(address);
 await sender(11,{});check();
 for(const address of axes)await axis(address,sender,check);
 if(needed.has(2)||needed.has(6))await prepare("dm",sender,check);
 if(needed.has(3))await prepare("servo",sender,check);
 check();
}
window.XgxAutoEnable={cancel,ticket,prepare,group,active:()=>working>0};
})();
