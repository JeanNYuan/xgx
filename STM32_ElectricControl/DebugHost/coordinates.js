(function(){
"use strict";
const id=x=>document.getElementById(x),live=()=>!!fresh()&&!!poseSnapshot&&performance.now()-lastPoseMs<1500;
let pending=null,timer=null;
function reset(){clearTimeout(timer);timer=null;pending=null;}
function preview(){
 if(!live()){text("worldTargetRaw","等待坐标参数回读");return;}
 try{const q=P.worldToPosition(number("dmWorldTarget"),poseSnapshot);text("worldTargetRaw","将发送DM目标 "+q.toFixed(5)+" rad");}catch(e){text("worldTargetRaw",e.message);}
}
function render(){
 const ready=live(),s=poseSnapshot,manual=!!manualReady()&&controlSnapshot?.mode!==2;
 for(const k of ["moveDmWorld","applyWorldConfig","calibrate5","calibrate6"])id(k).disabled=!ready||!manual||actionBusy||!!pending;
 if(ready&&snapshot.dm.state!==0)id("applyWorldConfig").disabled=true;
 text("worldActual",ready&&(s.flags&1)?s.theta.toFixed(2)+"°":"—");
 text("worldConfigRead",ready?(s.valid?"":"基准失效，请重新标定。")+"DM "+s.reference.toFixed(4)+" rad = 世界 "+s.angle.toFixed(2)+"°；控制值增大为"+(s.direction===1?"逆时针":"顺时针")+"；已解除−5～−1rad限位；当前编码范围±12.5 rad":"等待支持坐标的新固件");
 text("polarR",ready&&(s.flags&2)?s.radius.toFixed(2)+" mm":"未标定 / 无新反馈");
 text("polarZ",ready&&(s.flags&4)?s.height.toFixed(2)+" mm":"未标定 / 无新反馈");
 text("polarXY",ready&&(s.flags&3)===3?"x前 "+s.x.toFixed(2)+" mm，y左 "+s.y.toFixed(2)+" mm":"r标定后显示抓取点x/y");
 text("polarLimitStatus",ready&&(s.flags&1)&&!P.dmPositionAllowed(snapshot.dm.position)?"当前位置反馈超出软件目标范围；请核对设零后的坐标，系统不会自动回拉。":"软件仅限制发送的目标，不代表机械硬限位或过冲保护。");
 for(let address=5;address<=6;address++){
  const axis=ready?s.axes[address-5]:null;
  text("axisCalRead"+address,axis?.calibrated?"设备：每转 "+axis.scale+" mm，参考 "+axis.value+" mm @ "+axis.degrees.toFixed(3)+"°，PPR="+axis.ppr:"尚未标定；不会把脉冲当作毫米");
 }
 if(pending?.accepted&&s!==pending.before){
  const match=pending.axis?(()=>{const a=s.axes[pending.axis-5],w=pending.wanted;return a.calibrated&&a.ppr===w.ppr&&Math.abs(a.scale-w.scale)<.001&&Math.abs(a.value-w.value)<.001&&Math.abs(a.degrees-w.degrees)<.001;})():Math.abs(s.reference-pending.wanted.reference)<.0001&&Math.abs(s.angle-pending.wanted.angle)<.001&&s.direction===pending.wanted.direction;
  if(match){reset();text("poseStatus","已由设备回读确认标定参数；参数存RAM，复位恢复。");}
 }
 preview();
}
async function configure(action,args,wanted,axis=0){
 if(!live()||pending)return;
 const request={before:poseSnapshot,wanted,axis,accepted:false};pending=request;render();
 const ok=await act(action,args);if(pending!==request)return;
 if(!ok){reset();text("poseStatus","标定未应用，请查看通信提示");render();return;}
 request.accepted=true;text("poseStatus","命令已接受，等待设备回读确认…");render();
 if(pending)timer=setTimeout(()=>{reset();text("poseStatus","尚未确认标定回读，请检查连接");render();},2500);
}
id("dmWorldTarget").oninput=preview;
id("moveDmWorld").onclick=()=>{try{void act(33,{position:number("dmWorldTarget"),velocity:number("dmSpeed")});}catch(e){notify(e.message,true);}};
id("applyWorldConfig").onclick=()=>{try{const reference=number("worldReference"),angle=number("worldReferenceAngle"),direction=number("worldDirection");void configure(34,{position:reference,velocity:angle,vx:direction},{reference,angle:P.wrapDegrees(angle),direction});}catch(e){notify(e.message,true);}};
for(const address of [5,6]){
 id("calibrate"+address).onclick=()=>{
  try{const axis=snapshot?.motors[address-1];if(!axis?.online||axis.age>=1200||Math.abs(axis.speed)>1)throw Error("请先等该轴在线并停稳，再记录参考位置");
   const scale=number("axisScale"+address),value=number("axisReference"+address),ppr=number("axisPpr"+address),degrees=axis.position;
   if(!scale||!Number.isInteger(ppr)||ppr<=0||(address===6&&value<0))throw Error("每转位移须非零、PPR须为正整数、半径须非负");
   void configure(35,{address,pulses:ppr,position:scale,velocity:value,vx:degrees},{scale,value,degrees,ppr},address);
  }catch(e){notify(e.message,true);}
 };
}
window.XgxCoordinates={render,receive:render,reset};render();
})();
