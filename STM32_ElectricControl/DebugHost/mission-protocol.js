(function(root){
"use strict";
const names=["state","mode","rings","ringSeq","phase","group","step","fault","profileMask","profileHash","slotA","slotB","held","target","runId","events","duplicates","started","lineFrames","lineAge","blockFrames","blockAge","dx","dy","deg","aligned","blockState","blockColor","blockPhase","grabEvents","groupCount","waitingConfirm"];
const legacyGroupNames=["取第1块 · 观察位","抓第1块并存A","取第2块 · 观察位","抓第2块并存B","取第3块 · 观察位","抓第3块并保持","手持块 · 放料观察位","放下手持块","取出A并到观察位","放下A物块","取出B并到观察位","放下B物块"];
const groupNames=Array.from({length:12},(_,i)=>"动作组"+(i+1));
const stateNames=["待命","循迹到取料区","执行观察位动作","视觉精对位","执行取放动作","携料循迹到放料区","流程完成","故障停止","任务已停止","动作组测试"];
const faults={0:"无",1:"KEY0/全部失能锁存",2:"模拟联调心跳超时",3:"机构离线、失能或堵转",4:"机构命令发送/执行失败",5:"动作步骤等待超时",6:"物块颜色重复或库存不一致",7:"视觉对位等待超时",8:"循迹视觉断流",9:"本段循迹超过120秒"};
function finite(value,label){if(!Number.isFinite(value)||!Number.isFinite(Math.fround(value)))throw Error(label+"不是有效数值");return value;}
function integer(value,min,max,label){if(!Number.isInteger(value)||value<min||value>max)throw Error(label+"超出范围");return value;}
function raw(action){const p=new Uint8Array(32);p[0]=action;return p;}
function control(op,{group=0,armed=false,hash=0,speed=80,single=false,batch=false,index=0,session=0}={}){const p=raw(26),v=new DataView(p.buffer);p[1]=integer(op,0,11,"操作");p[2]=integer(group,0,11,"动作组");p[3]=armed?165:0;if(single&&batch)throw Error("单步与批次不能同时选择");p[4]=batch?2:single?1:0;p[5]=integer(index,0,15,"步骤");v.setUint32(12,session>>>0,true);if(op===9||op===10){if(speed<=0)throw Error("循迹速度必须大于0");v.setFloat32(8,finite(speed,"循迹速度"),true);}else v.setUint32(8,hash>>>0,true);return p;}
function groupHeader(group,count,seal=false){const p=raw(27);p[1]=integer(group,0,11,"动作组");p[3]=seal?255:0;new DataView(p.buffer).setUint32(24,integer(count,0,16,"步骤数"),true);return p;}
function step(group,index,s,profile){
 const p=raw(27),v=new DataView(p.buffer);p[29]=s.parallel?1:0;p[1]=integer(group,0,11,"动作组");p[2]=integer(index,0,15,"步骤");p[3]=integer(s.type,1,8,"步骤类型");
 if(![1,2,3,4,5,6,7,8].includes(s.type))throw Error("不支持的步骤类型");
 p[4]=[1,7].includes(s.type)?integer(s.device,5,6,"轴地址"):s.type===3?integer(s.device,7,7,"7号转盘ID（原8号夹爪需改为SG90步骤）"):0;
 p[5]=integer(s.acc??100,0,255,"加速度档位");
 const ms=integer(s.duration??1000,0,[3,5].includes(s.type)?30000:60000,"动作时间"),timeout=integer(s.timeout??15000,500,120000,"超时");
 v.setUint32(16,ms,true);v.setUint32(20,timeout,true);
 if([3,4,5].includes(s.type)&&timeout<=ms)throw Error("步骤超时必须大于动作时间");
 if(s.type===1){
  const pulses=integer(s.target,-2147483648,2147483647,"绝对脉冲"),ppr=profile.ppr[String(s.device)];
  if(!profile.pprConfirmed||!Number.isFinite(ppr)||ppr<=0)throw Error("请先确认5/6号驱动器的每转脉冲数");
  v.setInt32(8,pulses,true);v.setFloat32(12,finite(pulses*360/ppr,"预期角度"),true);v.setUint16(6,integer(s.speed,1,3000,"RPM"),true);
 }else if(s.type===2){if(s.needsZeroTeach)throw Error("云台零点已改变，请重新示教或修改本步目标位置");if(s.target===null||s.target===undefined||(s.target< -12.5||s.target> 12.5)||s.speed<=0)throw Error("云台目标范围−12.5～12.5rad，速度须大于0");v.setFloat32(8,finite(s.target,"云台目标"),true);v.setFloat32(12,finite(s.speed,"云台速度"),true);}
 else if(s.type===6){if(s.needsZeroTeach)throw Error("云台零点已改变，请重新示教世界角度");if(s.target===null||s.target===undefined||s.target<0||s.target>=360||s.speed<=0)throw Error("世界角度须为0～360°，速度大于0");v.setFloat32(8,finite(s.target,"世界角度"),true);v.setFloat32(12,finite(s.speed,"云台速度"),true);}
 else if(s.type===7){if(s.target===null||s.target===undefined||(s.device===6&&s.target<0))throw Error("请输入有效毫米目标，半径须非负");v.setFloat32(8,finite(s.target,"毫米目标"),true);v.setUint16(6,integer(s.speed,1,3000,"RPM"),true);}
 else if(s.type===3){if(s.target===null||s.target===undefined||s.target<0||s.target>240)throw Error("舵机角度范围0～240°");v.setFloat32(8,finite(s.target,"舵机角度"),true);if(s.timedGrip)throw Error("7号转盘按反馈到位；夹爪请选择SG90 PWM步骤");}
 else if(s.type===5){v.setUint32(8,integer(s.target,500,2500,"SG90脉宽μs"),true);}
 return p;
}
function line(error=0,flags=0,session=0){const p=raw(28),v=new DataView(p.buffer);p[1]=1;v.setInt32(8,integer(error,-320,320,"循迹像素偏差"),true);p[12]=integer(flags,0,3,"循迹标志");v.setUint32(24,session>>>0,true);return p;}
function ring(id,color,session=0){const p=raw(28);p[1]=2;if(!"RGB".includes(color)||color.length!==1)throw Error("色环颜色无效");p[4]=color.charCodeAt(0);new DataView(p.buffer).setUint32(8,integer(id,0,65535,"事件ID"),true);new DataView(p.buffer).setUint32(24,session>>>0,true);return p;}
function block(phase,color,dx,dy,deg,aligned,state,session=0){const p=raw(28),v=new DataView(p.buffer);p[1]=3;p[2]=integer(phase,1,6,"视觉阶段");if(!["R","G","B","?"].includes(color))throw Error("颜色无效");p[3]=color.charCodeAt(0);v.setInt32(8,integer(dx,-2000,2000,"dx"),true);v.setInt32(12,integer(dy,-2000,2000,"dy"),true);v.setInt32(16,integer(deg,-18000,18000,"偏角×100"),true);p[20]=aligned?1:0;p[21]=integer(state,0,9,"视觉状态");v.setUint32(24,session>>>0,true);return p;}
function hash(profile){let h=2166136261;profile.groups.forEach((g,gi)=>{h=Math.imul(h^g.steps.length,16777619)>>>0;g.steps.forEach((s,i)=>{for(const b of step(gi,i,s,profile))h=Math.imul(h^b,16777619)>>>0;});});return h;}
function batches(steps){
 let devices=new Set();
 steps.forEach((s,i)=>{
  if(!s.parallel)devices=new Set();
  if(s.parallel&&i===0)throw Error("首步不能合并到上一步");
  if(s.type===8&&(s.parallel||steps[i+1]?.parallel))throw Error("人工确认须单独执行");
  const key=[1,7].includes(s.type)?"axis"+s.device:[2,6].includes(s.type)?"dm":s.type===3?"servo"+s.device:s.type===5?"sg90":null;
  if(key&&devices.has(key))throw Error("同一并行批次不能重复控制同一个设备");
  if(key)devices.add(key);
 });
}
function groupHash(profile,index){const g=profile.groups[index];batches(g.steps);let h=Math.imul(2166136261^g.steps.length,16777619)>>>0;g.steps.forEach((s,i)=>{for(const b of step(index,i,s,profile))h=Math.imul(h^b,16777619)>>>0;});return h;}
function telemetry(p){if(p.length!==160)throw Error("联调状态长度不匹配");const v=new DataView(p.buffer,p.byteOffset,p.byteLength);if(v.getUint32(0,true)!==1)throw Error("联调状态版本不匹配");const out={time:v.getUint32(4,true)};names.forEach((n,i)=>out[n]=["dx","dy","deg"].includes(n)?v.getInt32(8+4*i,true):v.getUint32(8+4*i,true));out.speed=v.getFloat32(136,true);out.completed=v.getUint32(140,true);out.features=v.getUint32(144,true);out.queriedGroup=v.getUint32(148,true);out.groupHash=v.getUint32(152,true);out.middle=v.getUint32(156,true);return out;}
function normalizeGroups(p){
 const migrate=p.groupUiVersion!==2;
 if(migrate){
  p.groups.forEach((g,i)=>{if(g.name.replace(/\s/g,"")===legacyGroupNames[i].replace(/\s/g,""))g.name=groupNames[i];});
  p.visibleGroups=4;p.groupUiVersion=2;
 }
 p.visibleGroups=Math.max(4,Math.min(12,Number.isInteger(p.visibleGroups)?p.visibleGroups:4));
 p.groups.forEach((g,i)=>{if(g.steps.length||(migrate&&g.name!==groupNames[i]))p.visibleGroups=Math.max(p.visibleGroups,i+1);});
 return p;
}
function defaults(){return {version:1,groupUiVersion:2,visibleGroups:4,ppr:{5:3200,6:3200},pprConfirmed:false,speed:80,groups:groupNames.map(name=>({name,reviewed:false,steps:[]}))};}
function validateProfile(p){if(p?.version!==1||!Array.isArray(p.groups)||p.groups.length!==12||!p.ppr)throw Error("动作文件版本或12组结构无效");p.groups.forEach((g,gi)=>{if(!Array.isArray(g.steps)||g.steps.length>16||typeof g.name!=="string")throw Error("动作组内容无效");g.steps.forEach((s,i)=>step(gi,i,s,p));});return p;}
const api={groupNames,normalizeGroups,stateNames,faults,control,groupHeader,groupHash,step,line,ring,block,hash,telemetry,defaults,validateProfile};api.batches=batches;root.MissionProtocol=api;if(typeof module!=="undefined")module.exports=api;
})(globalThis);

