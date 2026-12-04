(function(){
"use strict";
const button=document.getElementById("dmSetZero"),status=document.getElementById("dmZeroStatus");
let seenRequests=null,seenCount=null,localPending=false,pendingBaseline=0;
const live=()=>!!fresh()&&!!dmZeroSnapshot&&performance.now()-lastDmZeroMs<1400;
function render(){
 const valid=live(),dm=snapshot?.dm,ready=valid&&!dmZeroSnapshot.safetyFault&&dm.online&&dm.age<500&&!snapshot.latched&&dm.state===0&&Math.abs(dm.speed)<0.1&&dmZeroSnapshot.state!==1;
 button.disabled=!ready||localPending||actionBusy||!!window.XgxGroups?.locked();
 if(localPending||dmZeroSnapshot?.state===1)for(const id of ["dmEnable","moveDm","applyDmRoute"])document.getElementById(id).disabled=true;
 if(!valid){status.textContent="设置零点需要本次更新的固件；先失能DM并停稳。";return;}
 if(dmZeroSnapshot.safetyFault){status.textContent="云台线路保护已锁存（"+dmZeroSnapshot.safetyFault+"）：已停止并禁止重使能。检查线束及位置后复位；不要用设零绕过保护。";return;}
 const states=["先失能并摆到需要的位置，再将当前位置设为零点。","零点指令已发送，等待新的位置回读…","新的位置反馈已接近0；保持失能，请重新示教旧云台步骤。","零点回读超时：未确认成功，请查看CAN2状态。","零点确认被全部失能中止。"];
 status.textContent=states[dmZeroSnapshot.state]??"等待状态";
 if(dmZeroSnapshot.state!==1&&dm.state!==0)status.textContent+=" 当前DM未失能，暂不能设零。";
}
function receive(){
 const requests=dmZeroSnapshot.requests;
 if(seenRequests!==null&&requests>seenRequests)window.XgxGroups?.invalidateGimbal();
 seenRequests=requests;
 if(localPending&&requests>pendingBaseline)localPending=dmZeroSnapshot.state===1;
 if(dmZeroSnapshot.state===2&&seenCount!==dmZeroSnapshot.count)document.getElementById("dmPosition").value=0;
 seenCount=dmZeroSnapshot.count;
 render();
}
button.onclick=async()=>{
 if(button.disabled)return;
 pendingBaseline=dmZeroSnapshot.requests;localPending=true;render();
 if(await act(30)){
  document.getElementById("dmPosition").value=0;window.XgxGroups?.invalidateGimbal();
  notify("保存当前位置为零点的指令已发送；等待位置回读确认，确认后再手动使能。");
 }else localPending=false;
 render();
};
window.XgxDmZero={render,receive,canConfirm:()=>live()&&!localPending&&[0,2].includes(dmZeroSnapshot.state)&&!dmZeroSnapshot.safetyFault&&!!snapshot?.dm?.online,reset(){seenRequests=seenCount=null;localPending=false;}};render();
})();
