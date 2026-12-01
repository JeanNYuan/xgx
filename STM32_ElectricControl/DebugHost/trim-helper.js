(function(root){
 "use strict";
 function suggest(base,distance,forward,yawDeg,lever){
  if(!Array.isArray(base)||base.length!==6||!base.every(Number.isFinite))throw Error("缺少设备当前校准参数");
  if(![distance,forward,yawDeg,lever].every(Number.isFinite)||lever<=0)throw Error("测量值无效");
  if(distance<50)throw Error("实际横移距离不足50mm，先确认小车确实向侧面平移；原地旋转应先检查轮位、轮向和轮子接地");
  if(Math.abs(yawDeg)>15)throw Error("转角超过15°，简单比例估算不可靠；先短距离测试并小步手调偏航补偿");
  if(Math.abs(forward)>distance*0.5)throw Error("前后漂移已超过横移距离的一半，请先确认运动方向及轮子接地，再小步手调");
  const value=base.slice();
  // First-order measured cross coupling; take half the estimated correction.
  const rawForward=base[4]-0.5*forward/distance;
  const rawYaw=base[5]-0.5*lever*(yawDeg*Math.PI/180)/distance;
  value[4]=Math.max(-0.5,Math.min(0.5,rawForward));
  value[5]=Math.max(-0.5,Math.min(0.5,rawYaw));
  return {value,limited:value[4]!==rawForward||value[5]!==rawYaw};
 }
 const api={suggest};root.StrafeTrimHelper=api;if(typeof module!=="undefined")module.exports=api;
})(globalThis);
