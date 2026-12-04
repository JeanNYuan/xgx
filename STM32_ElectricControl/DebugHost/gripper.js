(function(){
"use strict";
const g=id=>document.getElementById("grip"+id);
function live(){return !!fresh()&&!!gripperSnapshot&&performance.now()-lastGripperMs<1200;}
function ready(){return live()&&gripperSnapshot.initialized&&!gripperSnapshot.fault&&!snapshot.latched&&!gripperSnapshot.latched;}
function render(){
 const valid=live(),s=gripperSnapshot,blocked=actionBusy||!!window.XgxGroups?.locked();
 for(const id of ["Close","Open","Apply","Hold","Off"])g(id).disabled=!ready()||blocked;
 g("State").textContent=!valid?"等待新固件PWM状态":s.latched?"全部失能已锁存":s.fault?"PWM控制器故障":s.enabled?(s.moving?"脉宽渐变中":"PWM持续保持"):"脉冲关闭，待命";
 g("PulseRead").textContent=valid?s.pulse+" μs":"—";g("TargetRead").textContent=valid?s.target+" μs":"—";
 g("Remaining").textContent=valid?s.remaining+" ms":"—";
 g("Status").textContent=!valid?"请烧录最新ROBOT_MISSION。SG90用PD15，不再接8号总线串口。":s.latched?"KEY0/全部失能已锁存，需复位后恢复。":"本地PWM指令状态；SG90不回传实际角度或夹紧力。夹紧1600μs，松开2500μs，50Hz。";
}
async function command(op,pulse){
 try{
  if(!ready())throw Error("夹爪PWM未就绪，请核对固件和锁存状态");
  const durationMs=number("gripDuration");
  const ok=await act(29,{gripOp:op,pulseUs:pulse??number("gripPulse"),durationMs});
  if(ok){if(op===2)g("Pulse").value=1600;if(op===3)g("Pulse").value=2500;g("Slider").value=g("Pulse").value;log(op===2?"SG90夹紧目标1600μs":op===3?"SG90松开目标2500μs":op===4?"SG90脉冲关闭":op===5?"SG90停止渐变，保留PWM":"SG90目标脉宽已下发");}
 }catch(e){notify(e.message,true);}render();
}
g("Close").onclick=()=>command(2,1600);g("Open").onclick=()=>command(3,2500);g("Apply").onclick=()=>command(1);
g("Hold").onclick=()=>command(5,0);g("Off").onclick=()=>command(4,0);
g("Slider").oninput=()=>{g("Pulse").value=g("Slider").value;};g("Pulse").onchange=()=>{g("Slider").value=g("Pulse").value;};
window.XgxGripper={render,live};render();
})();
