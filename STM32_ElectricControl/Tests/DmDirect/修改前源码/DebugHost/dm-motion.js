(function(){
"use strict";
let pending=null,timer=null;
const accelerationText=value=>String(Number(value.toPrecision(7)));
const valid=()=>!!fresh()&&!!dmMotionSnapshot&&performance.now()-lastDmMotionMs<1200;
const names=["待命","规划运动中","目标保持","反馈过期或故障，轨迹已取消","已失能，轨迹已取消","发送/调度中断，轨迹已取消"];
function clear(message){clearTimeout(timer);timer=null;pending=null;if(message)text("dmAccelStatus",message);}
function confirm(){
 if(pending?.accepted&&valid()&&dmMotionSnapshot.revision!==pending.revision&&Math.abs(dmMotionSnapshot.acceleration-pending.value)<=Math.max(1e-6,pending.value*1e-6)){
  text("dmAccelStatus","已回读确认："+accelerationText(dmMotionSnapshot.acceleration)+" rad/s²；单机构与动作组共用。");clear();
 }
}
function render(){
 const live=valid(),p=dmMotionSnapshot,locked=!!window.XgxGroups?.locked();
 document.getElementById("applyDmAccel").disabled=!live||snapshot?.latched||actionBusy||!!pending||locked||p?.state===1||dmZeroSnapshot?.state===1||(snapshot?.dm.online&&Math.abs(snapshot.dm.speed)>=.1);
 document.getElementById("readDmAccel").disabled=!live||!!pending;
 text("dmAccelDevice",live?accelerationText(p.acceleration)+" rad/s²":"等待支持规划的新固件回读");
 text("dmMotionState",live?(names[p.state]??p.state):"等待规划状态");
 text("dmMotionReference",live?"规划位置 "+p.position.toFixed(3)+" rad · 规划速度 "+p.velocity.toFixed(3)+" rad/s · 剩余 "+p.remaining.toFixed(2)+" s":"—");
 if(!live||pending||p?.state===5||p?.state===3)document.getElementById("moveDm").disabled=!live||!!pending||actionBusy||locked||!snapshot?.dm.online||![0,1].includes(snapshot?.dm.state)||snapshot?.latched;
}
document.getElementById("readDmAccel").onclick=()=>{
 if(!valid()||pending)return;
 document.getElementById("dmAccel").value=accelerationText(dmMotionSnapshot.acceleration);
 text("dmAccelStatus","已填入设备RAM当前值；修改后点击应用。");
};
document.getElementById("applyDmAccel").onclick=async()=>{
 if(pending||actionBusy)return;
 let request=null;
 try{
  const value=number("dmAccel");
  if(!Number.isFinite(value)||value<.01||value>1000)throw Error("云台加速度范围0.01～1000 rad/s²");
  if(!valid())throw Error("请先烧录并运行支持云台规划的新固件");
  if(dmMotionSnapshot.state===1)throw Error("请等云台运动结束再修改加速度");
  request={value,revision:dmMotionSnapshot.revision,accepted:false};pending=request;
  text("dmAccelStatus","正在应用云台加速度…");refreshButtons();
  const ok=await act(31,{acceleration:value});
  if(pending!==request)return;
  if(!ok){clear("未应用成功，请查看通信记录");refreshButtons();return;}
  request.accepted=true;text("dmAccelStatus","固件已接受，等待设备回读确认…");confirm();
  if(pending)timer=setTimeout(()=>{clear("尚未确认回读，请检查连接并重新读取设备");refreshButtons();},2500);
  refreshButtons();
 }catch(e){if(request&&pending!==request)return;clear(e.message);notify(e.message,true);refreshButtons();}
};
window.XgxDmMotion={render,receive(){confirm();render();},reset(){clear("设备连接已重置；云台加速度复位后恢复2 rad/s²，请重新读取。");}};
render();
})();
