(function(root){
"use strict";
function crc16(data){let crc=65535;for(const b of data){crc^=b<<8;for(let n=0;n<8;n++)crc=((crc<<1)^((crc&32768)?4129:0))&65535;}return crc;}
function frame(kind,seq,payload){const b=new Uint8Array(payload.length+12),v=new DataView(b.buffer);b.set([165,90,1,kind]);v.setUint32(4,seq,true);v.setUint16(8,payload.length,true);b.set(payload,10);v.setUint16(b.length-2,crc16(b.subarray(2,b.length-2)),true);return b;}
function command(seq,action,args={}){
 const p=new Uint8Array(32),v=new DataView(p.buffer);
 const a={address:args.address??5,rpm:args.rpm??350,acc:args.acc??250,pulses:args.pulses??0,position:args.position??0,velocity:args.velocity??0.5,vx:args.vx??0,vy:args.vy??0,omega:args.omega??0};
 if(!Number.isInteger(action)||action<0||(action>25&&action!==29&&action!==30&&action!==32&&action!==33&&action!==34&&action!==35))throw Error("未知命令");
 for(const x of Object.values(a))if(!Number.isFinite(x))throw Error("参数必须是有效数字");
 for(const x of [a.position,a.velocity,a.vx,a.vy,a.omega])if(!Number.isFinite(Math.fround(x)))throw Error("参数超出固件32位浮点数范围");
 for(const [x,min,max] of [[a.address,1,action===17?257:action>=20?8:6],[a.rpm,0,3000],[a.acc,0,255],[a.pulses,-2147483648,2147483647]])if(!Number.isInteger(x)||x<min||x>max)throw Error("整数参数超出范围");
 p[0]=action;p[1]=a.address;v.setUint16(2,a.rpm,true);p[4]=a.acc;v.setInt32(8,a.pulses,true);
 v.setFloat32(12,a.position,true);v.setFloat32(16,a.velocity,true);v.setFloat32(20,a.vx,true);v.setFloat32(24,a.vy,true);v.setFloat32(28,a.omega,true);
 if(action>=20&&action<=25){
  if(a.address!==7)throw Error("舵机ID只保留7号转盘；夹爪改用SG90 PWM");
  if(action===20){
   if(!Number.isInteger(args.servoPosition)||args.servoPosition<0||args.servoPosition>1000||!Number.isInteger(args.durationMs)||args.durationMs<0||args.durationMs>30000)throw Error("舵机位置0～1000，运行时间0～30000ms");
   v.setUint16(2,args.durationMs,true);v.setUint32(8,args.servoPosition,true);
  }
 }
 if(action===6&&(!dmPositionAllowed(a.position)||a.velocity<=0))throw Error("云台目标必须在−12.5～12.5 rad，速度须大于0");
 if(action===33&&(a.velocity<=0))throw Error("云台速度须大于0");
 if(action===34&&(Math.abs(a.position)>12.5||![-1,1].includes(a.vx)))throw Error("世界角度标定无效");
 if(action===35&&(![5,6].includes(a.address)||a.pulses<=0||!a.position||(a.address===6&&a.velocity<0)))throw Error("直线轴标定无效");
 if(action===32){
  if(![0,1,2,3,4].includes(args.controlMode))throw Error("控制模式无效");p[1]=args.controlMode;
  const speed=args.controlSpeed??120,cruise=args.controlCruise??360;
  if(!Number.isFinite(speed)||!Number.isFinite(cruise)||!Number.isFinite(Math.fround(speed))||!Number.isFinite(Math.fround(cruise))||speed<=0||cruise<=0)throw Error("速度必须为可表示的正数");
  v.setFloat32(12,speed,true);v.setFloat32(16,cruise,true);
 }
 if(action===17){if(![1,257].includes(a.address))throw Error("使能 ID 仅支持 1 或 257");p[1]=a.address===1?1:2;}
 if(action===16){
  if(![1,2].includes(a.address)||!Array.isArray(args.trim)||args.trim.length!==6)throw Error("校准参数无效");
  args.trim.forEach((x,i)=>{if(!Number.isFinite(x)||(i<4?(x<0.5||x>1.5):(x<-.5||x>.5)))throw Error("校准参数超出范围");v.setFloat32(8+4*i,x,true);});
 }
 if(action===19){
  if(!Array.isArray(args.motion)||args.motion.length!==6)throw Error("缺少直行与缓启动参数");
  args.motion.forEach((x,i)=>{if(!Number.isFinite(x)||(i<4?Math.abs(x)>.5:i===4?(x<20||x>1000):x!==0))throw Error("直行或加速度参数超出范围");v.setFloat32(8+4*i,x,true);});
 }
 if(action===29){
  if(!Number.isInteger(args.gripOp)||args.gripOp<1||args.gripOp>5||!Number.isInteger(args.durationMs)||args.durationMs<0||args.durationMs>30000)throw Error("夹爪操作或时间无效");
  if(args.gripOp===1&&(!Number.isInteger(args.pulseUs)||args.pulseUs<500||args.pulseUs>2500))throw Error("夹爪脉宽500～2500μs");
  p[1]=args.gripOp;v.setUint32(8,args.pulseUs??0,true);v.setUint32(12,args.durationMs,true);
 }
 return frame(16,seq,p);
}
class Parser{
 constructor(onFrame,onError=()=>{}){this.buffer=new Uint8Array();this.onFrame=onFrame;this.onError=onError;}
 push(chunk){
  const merged=new Uint8Array(this.buffer.length+chunk.length);merged.set(this.buffer);merged.set(chunk,this.buffer.length);this.buffer=merged;
  while(this.buffer.length>=10){
   const b=this.buffer,v=new DataView(b.buffer,b.byteOffset,b.byteLength),size=v.getUint16(8,true);
   if(b[0]!==165||b[1]!==90||b[2]!==1||!((b[3]===17&&size===8)||(b[3]===32&&size===292)||(b[3]===33&&(size===72||size===96))||(b[3]===34&&size===168)||(b[3]===35&&size===160)||(b[3]===36&&size===64)||(b[3]===37&&size===32)||(b[3]===39&&size===48)||(b[3]===40&&size===104))){this.buffer=b.slice(1);continue;}
   if(b.length<size+12)return;
   if(crc16(b.subarray(2,size+10))!==v.getUint16(size+10,true)){this.onError("CRC 错误");this.buffer=b.slice(1);continue;}
   const item={kind:b[3],seq:v.getUint32(4,true),payload:b.slice(10,size+10)};this.buffer=b.slice(size+12);this.onFrame(item);
  }
 }
}
function telemetry(payload){
 if(payload.length!==292)throw Error("固件状态帧版本不匹配");
 const v=new DataView(payload.buffer,payload.byteOffset,payload.byteLength),u=o=>v.getUint32(o,true),i=o=>v.getInt32(o,true),f=o=>v.getFloat32(o,true);
 const motors=Array.from({length:6},(_,n)=>{const o=32+n*32;return{id:n+1,online:!!u(o),age:u(o+4),position:f(o+8),speed:i(o+12),error:f(o+16),flags:u(o+20),result:i(o+24),done:u(o+28)};});
 return{time:u(0),firmware:u(4),vision:!!(u(8)&1),block:!!(u(8)&2),blockOnly:!!(u(8)&4),latched:!!(u(8)&256),pwmGripper:!!(u(8)&16),serialErrors:u(12),dropped:u(16),canErrors:u(20),badReplies:u(24),commands:u(28),motors,
 dm:{online:!!u(224),age:u(228),state:u(232),feedback:u(236),position:f(240),speed:f(244),torque:f(248),mos:u(252),rotor:u(256),errors:u(260)},
 line:{state:u(264),error:i(268),steer:i(272),frames:u(276),kp:f(280),ki:f(284),kd:f(288)}};
}
function servoTelemetry(payload){
 if(payload.length!==168)throw Error("舵机状态包长度不匹配");
 const v=new DataView(payload.buffer,payload.byteOffset,payload.byteLength),u=o=>v.getUint32(o,true),i=o=>v.getInt32(o,true);
 if(u(0)!==1)throw Error("舵机状态包版本不匹配");
 const items=[0,1].map(n=>{const o=8+n*80;return{id:u(o),online:!!u(o+4),age:u(o+8),position:i(o+12),voltage:u(o+16),temperature:u(o+20),loaded:u(o+24),mode:u(o+28),valid:u(o+32),result:i(o+36),tx:u(o+40),received:u(o+44),timeouts:u(o+48),bad:u(o+52),rxErrors:u(o+56),txErrors:u(o+60),voltageAge:u(o+64),loadAge:u(o+68),modeAge:u(o+72),tempAge:u(o+76)};});
 if(items[0].id!==7||items[1].id!==8)throw Error("舵机状态ID不匹配");
 return{time:u(4),items};
}
function gripperTelemetry(payload){
 if(payload.length!==64)throw Error("PWM夹爪状态包长度无效");
 const v=new DataView(payload.buffer,payload.byteOffset,payload.byteLength),u=i=>v.getUint32(i*4,true);
 if(u(0)!==1)throw Error("PWM夹爪状态版本无效");
 return {time:u(1),initialized:!!u(2),enabled:!!u(3),pulse:u(4),target:u(5),close:u(6),open:u(7),moving:!!u(8),remaining:u(9),completed:u(10),commands:u(11),errors:u(12),fault:u(13),latched:!!u(14),frequency:u(15)};
}
function dmZeroTelemetry(payload){
 if(payload.length!==32)throw Error("云台零点状态长度无效");const v=new DataView(payload.buffer,payload.byteOffset,payload.byteLength),u=i=>v.getUint32(i*4,true);if(u(0)!==1)throw Error("云台零点状态版本无效");return {time:u(1),state:u(2),count:u(3),requests:u(4),sent:u(5),safetyFault:u(6),safetyCount:u(7)};
}
function controlTelemetry(p){if(p.length!==48)throw Error("控制模式状态长度无效");const v=new DataView(p.buffer,p.byteOffset,p.byteLength),u=o=>v.getUint32(o,true);if(u(0)!==1)throw Error("控制模式状态版本无效");return{time:u(4),mode:u(8),stage:u(12),revision:u(16),reason:u(20),approach:v.getFloat32(24,true),cruise:v.getFloat32(28,true),wait:u(32),lineFrames:u(36),blockFrames:u(40),routeSupported:!!(u(44)&2),originalRoute:!!(u(44)&4),step:(u(44)>>>8)&255,steps:(u(44)>>>16)&255,cycle:u(44)>>>24};}
function dmPositionAllowed(q){return Number.isFinite(q)&&q>=-12.5&&q<=12.5;}
function wrapDegrees(a){return ((a%360)+360)%360;}
function motorToWorld(q,c={reference:-3.14,angle:180,direction:1}){return wrapDegrees(c.angle+(q-c.reference)*c.direction*180/Math.PI);}
function worldToPosition(degrees,c={reference:-3.14,angle:180,direction:1}){
 if(c.valid===false)throw Error("设零后世界角度基准失效，请重新标定");if(!Number.isFinite(degrees))throw Error("世界角度必须为有效数字");const delta=((degrees-c.angle)%360)*Math.PI/180;
 for(const k of [0,1,-1,2,-2,3,-3,4,-4]){const q=c.reference+c.direction*(delta+k*2*Math.PI);if(q>=-12.5-1e-6&&q<=12.5+1e-6)return Math.max(-12.5,Math.min(12.5,q));}
 throw Error("该世界角度超出DM当前可达范围（−12.5～12.5 rad）");
}
function poseTelemetry(p){if(p.length!==104)throw Error("圆柱坐标状态长度错误");const v=new DataView(p.buffer,p.byteOffset,p.byteLength),u=o=>v.getUint32(o,true),f=o=>v.getFloat32(o,true);if(u(0)!==1)throw Error("圆柱坐标状态版本错误");return{time:u(4),revision:u(8),flags:u(12),valid:!!(u(12)&256),reference:f(16),angle:f(20),direction:f(24),min:f(28),max:f(32),theta:f(36),radius:f(40),height:f(44),x:f(48),y:f(52),axes:[0,1].map(i=>{const o=56+24*i;return{calibrated:!!u(o),ppr:u(o+4),scale:f(o+8),value:f(o+12),degrees:f(o+16)};})};}
const api={dmPositionAllowed,wrapDegrees,motorToWorld,worldToPosition,poseTelemetry,controlTelemetry,dmZeroTelemetry,crc16,frame,command,Parser,telemetry,servoTelemetry,gripperTelemetry};root.RobotProtocol=api;if(typeof module!=="undefined")module.exports=api;
})(globalThis);

