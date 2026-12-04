(function(){
"use strict";
// Reuse app.js transport, sequence numbers, parser, ACK map and device history.
// This panel never opens another serial port or runs a second receive loop.
const M=MissionProtocol,g=id=>document.getElementById("ag"+id),KEY="xgx-actions-v2";
const feedback=new Map();
let state=null,stateAt=0,busy=false,launching=false,generation=0,lastBeat=0,queryAt=0,expectedRun=0,lastEvent="";
function defaults(){return M.defaults();}
function structural(p){
 if(p?.version!==1||!Array.isArray(p.groups)||p.groups.length!==12||!p.ppr)throw Error("动作文件结构无效");
 for(const group of p.groups){if(typeof group.name!=="string"||!Array.isArray(group.steps)||group.steps.length>16)throw Error("动作组格式无效");for(const s of group.steps)if(!s||![1,2,3,4,5,6,7,8].includes(s.type))throw Error("步骤类型无效");}
 return M.normalizeGroups(p);
}
let profile=defaults();
try{
 const saved=localStorage.getItem(KEY),old=localStorage.getItem("xgx-mission-profile-v1"),raw=saved||old;
 if(raw){
  const prior=JSON.parse(raw);
  const migrate=prior.groupUiVersion!==2;profile=structural(prior);
  try{if(migrate&&!localStorage.getItem(KEY+"-before-generic4"))localStorage.setItem(KEY+"-before-generic4",raw);localStorage.setItem(KEY,JSON.stringify(profile));}
  catch(e){log("动作草稿已载入，但迁移保存失败："+e.message);}
 }
}catch(e){log("动作草稿读取失败："+e.message);}
const index=()=>Number(g("Select").value)||0,group=()=>profile.groups[index()];
const active=()=>!!state&&[1,2,3,4,5,9].includes(state.state);
const locked=()=>busy||launching||active();
const live=()=>!!fresh()&&!!state&&performance.now()-stateAt<1200;
const supported=()=>live()&&snapshot.firmware===3&&!!(state.features&1);
const hash=()=>{try{return M.groupHash(profile,index());}catch{return null;}};
const matched=()=>supported()&&state.queriedGroup===index()&&!!(state.profileMask&(1<<index()))&&hash()!==null&&state.groupHash===hash();
function save(){try{localStorage.setItem(KEY,JSON.stringify(profile));g("Storage").textContent="已保存到本机浏览器；可导出JSON备份。";}catch(e){g("Storage").textContent="保存失败："+e.message;}}
function changed(){save();render();}
function el(tag,content,cls){const e=document.createElement(tag);if(content!==undefined)e.textContent=content;if(cls)e.className=cls;return e;}
function cancel(){window.XgxAutoEnable?.cancel();generation++;launching=false;}
function reset(){cancel();state=null;stateAt=0;lastEvent="";render();}
function receive(payload){
 state=M.telemetry(payload);stateAt=performance.now();
 if(launching&&(state.state===9||state.runId!==expectedRun))launching=false;
 const event=[state.runId,state.state,state.group,state.step,state.fault].join("/");
 if(event!==lastEvent){lastEvent=event;if(state.state===9)log("动作组 "+(state.group+1)+"：步骤 "+Math.min(state.step+1,state.groupCount)+" / "+state.groupCount);else if(state.state===6)log("动作组执行完成，底盘保持暂停");else if(state.fault)log("动作组停止："+(M.faults[state.fault]??state.fault));}
 render();
}
async function job(fn){
 if(locked()||actionBusy){notify("请先停止当前动作或等待命令完成",true);return;}
 const token=++generation;busy=true;refreshButtons();
 const check=()=>{if(token!==generation)throw Error("操作已取消");};
 try{await fn(check);}catch(e){if(token===generation){launching=false;notify(e.message,true);log(e.message);}}
 finally{busy=false;refreshButtons();}
}
async function command(action,args,check=()=>{}){
 check();const start=performance.now();while(pending.size){check();if(performance.now()-start>2200)throw Error("串口等待超时，请查看通信记录");await new Promise(r=>setTimeout(r,10));}
 check();const result=await send(action,args);check();return result;
}
function requireBoard(){if(!supported())throw Error("动作组与独立循迹需要本次更新的ROBOT_MISSION固件");if(snapshot.latched)throw Error("全部失能已锁存，请复位F407");}
function encodedSteps(){
 return group().steps.map((s,i)=>{try{return M.step(index(),i,s,profile);}catch(e){throw Error("动作组"+(index()+1)+" · 步骤"+(i+1)+"："+e.message);}});
}
async function upload(check){
 requireBoard();requireCoordinates();M.batches(group().steps);if(group().steps.some(s=>s.parallel)&&!(state.features&8))throw Error("并行动作需要本次更新的固件，请重新编译烧录");if(group().steps.some(s=>s.type===5)&&!(state.features&2))throw Error("请烧录支持SG90夹爪的新固件");const gi=index(),steps=encodedSteps(),wanted=M.groupHash(profile,gi);
 if(!steps.length)throw Error("请先给当前组添加步骤");
 g("Progress").textContent="正在下发“"+group().name+"”…";
 await command(27,M.groupHeader(gi,steps.length),check);for(const raw of steps)await command(27,raw,check);await command(27,M.groupHeader(gi,steps.length,true),check);
 const start=performance.now();while(performance.now()-start<1500){check();if(live()&&state.queriedGroup===gi&&(state.profileMask&(1<<gi))&&state.groupHash===wanted){log("“"+group().name+"”已核对设备回读");return;}await new Promise(r=>setTimeout(r,25));}
 throw Error("命令已接受，但未核对此组回读，请重新下发");
}
function requireCoordinates(){
 if(!group().steps.some(s=>[6,7].includes(s.type)))return;
 if(!(state.features&4))throw Error("请烧录支持世界坐标动作组的新固件");
 if(!poseSnapshot||performance.now()-lastPoseMs>=1500)throw Error("等待新坐标参数回读");
 for(const s of group().steps){
  if(s.type===6)P.worldToPosition(s.target,poseSnapshot);
  if(s.type===7){const a=poseSnapshot.axes[s.device-5];if(!a?.calibrated)throw Error(s.device+"号轴尚未标定毫米坐标，请先到云台页标定");
   const pulses=(a.degrees/360+(s.target-a.value)/a.scale)*a.ppr;if(!Number.isFinite(pulses)||pulses< -2147483648||pulses>2147483647)throw Error("毫米目标超出可表示的脉冲范围");}
 }
}
function batchRange(i){
 const steps=group().steps;let start=i,end=i+1;
 while(start>0&&steps[start].parallel)start--;
 while(end<steps.length&&steps[end].parallel)end++;
 return {start,end};
}
function run(physical,single=null,batch=false){return job(async check=>{
 requireBoard();if(batch&&!(state.features&16))throw Error("运行本批次需要本次新固件，请先烧录ROBOT_VISION_DEBUG");await upload(check);
 if(physical){const range=batch?batchRange(single):null;const steps=batch?group().steps.slice(range.start,range.end):single===null?group().steps:[group().steps[single]];await window.XgxAutoEnable?.group(steps,(action,args)=>command(action,args,check),check);check();}
 expectedRun=state.runId;launching=true;lastBeat=performance.now();
 await command(26,M.control(physical?6:7,{group:index(),armed:physical,single:single!==null&&!batch,batch,index:single??0}),check);
 notify(batch?"本批次已启动：同时执行，全部完成后停车，不执行后面的批次":physical?"当前动作组已启动，循迹已暂停；完成后手动继续循迹":"正在预演当前组，机构不动作，循迹保持暂停");
 });}
function startLine(){return job(async check=>{
 requireBoard();const speed=number("agLineSpeed");if(speed<=0)throw Error("循迹速度必须大于0");profile.speed=speed;save();cancelDrive(false);
 await command(26,M.control(10,{speed}),check);notify("已启动循迹；不进入自动接近和找环流程");log("开始循迹："+speed+" mm/s");
 });}
async function stop(){
 cancel();cancelDrive(false);
 try{await send(26,M.control(0));notify("已请求停车并停止动作组，保留夹持力矩；继续循迹需手动点击");}
 catch(e){notify(e.message,true);log(e.message);}
}
async function beforeDisconnect(){
 cancel();
 if(writer&&snapshot?.firmware===3&&(active()||snapshot.vision||busy))try{await Promise.race([send(26,M.control(0)),new Promise(resolve=>setTimeout(resolve,350))]);}catch(e){log("断开前停止请求未确认："+e.message);}
}
function render(){
 const blocked=locked(),ready=supported()&&!snapshot?.latched;
 g("LineStart").disabled=!ready||blocked||actionBusy||!!snapshot?.vision;
 g("LinePause").disabled=!writer||!(snapshot?.vision||active()||launching);
 g("LineStatus").textContent=!fresh()?"等待设备反馈":snapshot.vision?"循迹运行中":active()?"动作组执行中，循迹暂停":"已暂停 / 手动调试";
 g("GlobalStatus").textContent=active()?(state.state===9?"动作组"+(state.group+1)+" · 第"+Math.min(state.step+1,state.groupCount)+"步":"请先停止此前的完整任务"):(controlSnapshot?.mode===2?"视觉自动流程运行中；调机构前先返回手动":"手动示教 / 单独循迹 / 动作组，可独立调试");
 for(const id of ["Apply","Dry","Run"])g(id).disabled=!ready||blocked||actionBusy||!group()?.steps.length;
 g("Stop").disabled=!writer||!(blocked||snapshot?.vision);
 g("ConfirmStep").hidden=!live()||!state.waitingConfirm;
 g("ConfirmStep").disabled=!live()||!state.waitingConfirm||busy;
 const reason=!fresh()?"连接设备后可下发当前组":!supported()?"请烧录本次更新的ROBOT_MISSION；单机构控制仍可使用":matched()?"当前组已与设备RAM核对一致":"当前组尚未下发，或本地有修改";
 g("Applied").textContent=reason;
 const thisGroup=live()&&state.group===index();
 g("Progress").classList.toggle("bad",!!(thisGroup&&state.fault));
 g("PreviousResult").hidden=!(live()&&state.fault&&!thisGroup);if(!g("PreviousResult").hidden)g("PreviousResult").textContent="上次动作组"+(state.group+1)+"的结果（与当前组分开）："+(M.faults[state.fault]??state.fault); 
 if(!busy){g("Progress").textContent=!live()?"等待动作组反馈":launching?"等待固件执行状态…":state.state===9?"正在运行“"+(profile.groups[state.group]?.name??("组"+(state.group+1)))+"” · 步骤 "+Math.min(state.step+1,state.groupCount)+" / "+state.groupCount+(state.waitingConfirm?" · 等待人工确认":""):state.fault&&thisGroup?"本组上次运行停止："+(M.faults[state.fault]??state.fault):state.state===6&&thisGroup?"动作组完成。底盘保持暂停，可调整参数、再次运行或继续循迹。":"只需调当前组。可先预演，再单步测试和整组运行。";}
 for(const x of document.querySelectorAll("#agSteps input,#agSteps select,#agSteps button,#agName,#agSelect,#agAddGroup,#agCopyGroup,#agAddStep,#agImport,#agPpr5,#agPpr6,#agConfirmPpr"))x.disabled=blocked;
 if(blocked){for(const x of document.querySelectorAll("[data-drive],#axisEnable,#axisDisable,#moveAxis,#dmEnable,#dmDisable,#moveDm,#servoEnable,#servoMode,#servoMove,#servoMinus,#servoPlus,#servoUnload,#servoStop,#gripClose,#gripOpen,#gripApply,#gripHold,#gripOff,#applyAccel,#applyDmRoute,#startVision,#setGains"))x.disabled=true;}
 for(const card of document.querySelectorAll(".group-step"))card.classList.toggle("running",live()&&state.state===9&&state.group===index()&&Number(card.dataset.step)>=state.step&&Number(card.dataset.step)<(()=>{let end=state.step+1;while(end<group().steps.length&&group().steps[end].parallel)end++;return end;})());
 for(const [id,card]of feedback){const value=deviceStore.view(id,performance.now(),!!writer);const amount=id==="gripper"?value.values.pulse:value.values.position;card.children[1].textContent=Number.isFinite(amount)?amount.toFixed(id==="gripper"?0:2)+(id==="gripper"?" μs":id==="dm"?" rad":"°"):"—";card.children[2].textContent=value.online?value.status:(value.status==="等待反馈"?"等待设备反馈":"无新反馈"+(Number.isFinite(value.age)?" · "+Math.round(value.age)+" ms":""));card.children[2].className=value.tone;
  if(poseSnapshot&&performance.now()-lastPoseMs<1500){if(id==="dm"&&(poseSnapshot.flags&1)&&Number.isFinite(value.values.position))card.children[1].textContent=poseSnapshot.theta.toFixed(2)+"° 世界 / "+value.values.position.toFixed(3)+" rad";
   if((id==="4"||id==="5")&&(poseSnapshot.flags&(id==="4"?4:2)))card.children[1].textContent=(id==="4"?poseSnapshot.height:poseSnapshot.radius).toFixed(2)+" mm "+(id==="4"?"高度z":"半径r");}}
}
function selectView(name){
 cancelDrive(true);document.getElementById("manualView").hidden=name==="groupsView";document.getElementById("groupsView").hidden=name!=="groupsView";
 for(const b of document.querySelectorAll("[data-view]"))b.classList.toggle("active",b.dataset.view===name);
 if(name==="manualView")draw();
}
function populate(){
 const keep=index();g("Select").innerHTML="";for(let i=0;i<profile.visibleGroups;i++){const o=el("option",profile.groups[i].name==="动作组"+(i+1)?profile.groups[i].name:"动作组"+(i+1)+" · "+profile.groups[i].name);o.value=i;g("Select").appendChild(o);}g("Select").value=String(Math.min(keep,profile.visibleGroups-1));
 g("Ppr5").value=profile.ppr[5];g("Ppr6").value=profile.ppr[6];g("PprStatus").textContent=profile.pprConfirmed?"已确认换算参数":"尚未确认";build();
}
function field(parent,label,value,set,{min,max,step="any"}={}){const wrap=el("label",label),input=el("input");input.type="number";input.value=value??"";input.step=step;if(min!==undefined)input.min=min;if(max!==undefined)input.max=max;input.onchange=()=>{set(input.value.trim()===""?null:Number(input.value));changed();};wrap.appendChild(input);parent.appendChild(wrap);}
function teach(s){
 if(!fresh()||locked())throw Error("请连接设备并先停止动作组");
 const id=[1,7].includes(s.type)?String(s.device-1):[2,6].includes(s.type)?"dm":s.type===5?"gripper":"servo"+s.device,view=deviceStore.view(id,performance.now(),!!writer);
 if(!view.online||!Number.isFinite(s.type===5?view.values.pulse:view.values.position))throw Error("该设备的位置反馈过期或离线");
 if([2,6].includes(s.type)&&!P.dmPositionAllowed(view.values.position))throw Error("当前位置超出−12.5～12.5 rad，不能示教为运动目标");
 if([6,7].includes(s.type)){
  if(!poseSnapshot||performance.now()-lastPoseMs>=1500)throw Error("坐标反馈过期");
  if(s.type===6){if(!(poseSnapshot.flags&1))throw Error("世界角度基准失效或反馈过期");s.target=Number(poseSnapshot.theta.toFixed(5));}
  else{const a=poseSnapshot.axes[s.device-5];if(!a?.calibrated)throw Error("请先标定该轴的毫米坐标");s.target=Number((a.value+(view.values.position-a.degrees)*a.scale/360).toFixed(4));}
 }else if(s.type===5){s.target=Math.round(view.values.pulse);}else if(s.type===1){if(!profile.pprConfirmed)throw Error("请先核对并确认5/6号每转脉冲数");s.target=Math.round(view.values.position*profile.ppr[String(s.device)]/360);}else s.target=Number(view.values.position.toFixed(s.type===2?3:2));
 if([2,6].includes(s.type))delete s.needsZeroTeach;
 changed();build();notify("已将当前位置填入此步；尚未发送运动命令");
}
function confirmStepZero(s){
 if(locked()||!fresh())throw Error("请连接设备并停止动作后再确认");
 if(!window.XgxDmZero?.canConfirm())throw Error("请等待云台设零完成及新反馈；设零失败时不能确认旧目标");
 const copy={...s};delete copy.needsZeroTeach;M.step(index(),0,copy,profile);
 if(s.type===6){if(!poseSnapshot||performance.now()-lastPoseMs>=1500)throw Error("请等待新的世界坐标基准回读");P.worldToPosition(s.target,poseSnapshot);}
 delete s.needsZeroTeach;changed();build();notify("已确认本步目标沿用当前零点，目标数值未改变，机构未运动；请重新下发动作组");
}
function build(){
 const list=group();g("Name").value=list.name;g("Title").textContent=list.name==="动作组"+(index()+1)?list.name:"动作组"+(index()+1)+" · "+list.name;g("Steps").innerHTML="";
 if(!list.steps.length)g("Steps").appendChild(el("div","点击“添加步骤”，选择机构并读取当前位置作为目标。","group-empty"));
 list.steps.forEach((s,i)=>{
  const card=el("article",undefined,"group-step");card.dataset.step=i;const head=el("div",undefined,"group-step-head"),fields=el("div",undefined,"group-step-fields");head.appendChild(el("strong","步骤 "+(i+1)));
  const type=el("select");for(const [code,label]of [[1,"5/6号龙门架位置"],[2,"DM原始位置 rad"],[6,"DM世界角度 °"],[7,"龙门架半径r / 高度z mm"],[3,"7号转盘角度"],[5,"SG90夹爪脉宽"],[4,"等待"],[8,"人工确认"]]){const o=el("option",label);o.value=code;type.appendChild(o);}type.value=s.type;type.onchange=()=>{Object.assign(s,DebugDefaults.step(Number(type.value)));delete s.needsZeroTeach;changed();build();};head.appendChild(type);
  for(const [label,fn]of [["上移",()=>{if(i)[list.steps[i-1],list.steps[i]]=[s,list.steps[i-1]];}],["下移",()=>{if(i+1<list.steps.length)[list.steps[i+1],list.steps[i]]=[s,list.steps[i+1]];}],["删除",()=>list.steps.splice(i,1)]]){const b=el("button",label);b.onclick=()=>{fn();if(list.steps[0])list.steps[0].parallel=false;changed();build();};head.appendChild(b);}
  card.appendChild(head);
  let batch=1;for(let j=1;j<=i;j++)if(!list.steps[j].parallel)batch++;
  card.appendChild(el("p","执行批次 "+batch+(s.parallel?" · 与上一步同时启动":" · 等上一批全部完成后启动"),"hint"));
  if(i){const merge=el("button",s.parallel?"拆开 · 等上一步完成":"合并到上一步 · 同时启动");merge.onclick=()=>{s.parallel=!s.parallel;try{M.batches(list.steps);}catch(e){s.parallel=!s.parallel;notify(e.message,true);return;}changed();build();};card.appendChild(merge);}
  card.appendChild(fields);
  if([1,7].includes(s.type)||s.type===3){const label=el("label","设备"),device=el("select");for(const id of [1,7].includes(s.type)?[5,6]:s.device===8?[7,8]:[7]){const o=el("option",id+(id===7?" · 转盘":id===8?" · 已退役夹爪，请改SG90步骤":s.type===7?(id===5?" · 高度z":" · 半径r"):" · 龙门架"));o.value=id;device.appendChild(o);}device.value=s.device;device.onchange=()=>{s.device=Number(device.value);s.target=null;s.timedGrip=false;changed();build();};label.appendChild(device);fields.appendChild(label);}
  if([1,2,3,5,6,7].includes(s.type))field(fields,s.type===6?"世界角度 θ °":s.type===7?(s.device===5?"目标高度 z mm":"目标半径 r mm"):s.type===1?"目标绝对脉冲":s.type===2?"目标位置 rad":s.type===5?"SG90脉宽 μs":"目标角度 °",s.target,v=>{s.target=v;if([2,6].includes(s.type)){delete s.needsZeroTeach;build();}},{min:s.type===6||s.type===7&&s.device===6?0:s.type===5?500:s.type===3?0:s.type===2?-12.5:undefined,max:s.type===6?359.99999:s.type===5?2500:s.type===3?240:s.type===2?12.5:undefined,step:[1,5].includes(s.type)?1:"any"});
  if([1,2,6,7].includes(s.type))field(fields,[1,7].includes(s.type)?"速度 RPM":"速度上限 rad/s",s.speed,v=>s.speed=v,{min:[1,7].includes(s.type)?1:0});
  if(s.type===2)card.appendChild(el("p","直接按目标位置和速度上限执行，按实际反馈判断到位。","hint"));
  if([1,7].includes(s.type))field(fields,"加速度档位",s.acc,v=>s.acc=v,{min:0,max:255,step:1});
  if([3,4,5].includes(s.type))field(fields,s.type===5?"渐变/等待时间 ms":s.type===3?"运行时间 ms":"等待时间 ms",s.duration,v=>s.duration=v,{min:0,max:[3,5].includes(s.type)?30000:60000,step:1});
  field(fields,"步骤超时 ms",s.timeout,v=>s.timeout=v,{min:500,max:120000,step:100});
  if([2,6].includes(s.type)&&s.needsZeroTeach)card.appendChild(el("p","本步目标等待新零点确认：核对下面的目标数值，再点“确认本步目标沿用当前零点”；不必改成其他数值。","servo-power"));
  if(s.type===6){let hint="等待云台坐标回读";try{if(poseSnapshot)hint="对应DM "+P.worldToPosition(s.target,poseSnapshot).toFixed(5)+" rad；正前0°，正后180°，逆时针为正。";}catch(e){hint=e.message;}card.appendChild(el("p",hint,"hint"));}
  if(s.type===7)card.appendChild(el("p","绝对毫米目标，需先标定该轴；执行后等新反馈到位再继续下一步。目标须在实测机械行程内。","hint"));
  if(s.type===3&&s.device===8)card.appendChild(el("p","旧8号总线夹爪已停用，请将本步改为SG90夹爪脉宽并重新示教。","hint"));
  if(s.type===5)card.appendChild(el("p","固定50Hz：1600μs夹紧，2500μs松开。按时间完成，不代表实际夹牢；可加人工确认。","hint"));
  const buttons=el("div",undefined,"actions");if([1,2,3,5,6,7].includes(s.type)){const b=el("button",s.type===5?"读取当前PWM指令填入此步":"读取当前位置填入此步");b.onclick=()=>{try{teach(s);}catch(e){notify(e.message,true);}};buttons.appendChild(b);}
  if(s.type===2){const convert=el("button","将此步转换为世界角度");convert.onclick=()=>{try{if(!poseSnapshot?.valid||performance.now()-lastPoseMs>=1500)throw Error("请先等待有效的角度基准回读");if(s.needsZeroTeach||!P.dmPositionAllowed(s.target))throw Error("请先重新示教有效rad目标");s.target=Number(P.motorToWorld(s.target,poseSnapshot).toFixed(5));s.type=6;changed();build();notify("已转换此步草稿；请重新下发，机构未运动");}catch(e){notify(e.message,true);}};buttons.appendChild(convert);}
  if(s.type===7){const cal=el("button","前往毫米标定");cal.onclick=()=>{selectView("manualView");document.querySelector('[data-tab="gimbal"]').click();const input=document.getElementById("axisScale"+s.device);input.closest("details").open=true;input.scrollIntoView({block:"center"});input.focus();};buttons.appendChild(cal);}
  if(s.type===5)for(const [label,pulse]of [["夹紧1600μs",1600],["松开2500μs",2500]]){const b=el("button",label);b.onclick=()=>{s.target=pulse;changed();build();};buttons.appendChild(b);}
  if([2,6].includes(s.type)&&s.needsZeroTeach){const confirm=el("button","确认本步目标沿用当前零点（不运动）","primary");confirm.onclick=()=>{try{confirmStepZero(s);}catch(e){notify(e.message,true);}};buttons.appendChild(confirm);}
  const range=batchRange(i);if(range.end-range.start>1){const batch=el("button","运行本批次 · 步骤"+(range.start+1)+"～"+range.end,"primary");batch.onclick=()=>run(true,i,true);buttons.appendChild(batch);}
  const one=el("button","只运行此步");one.onclick=()=>run(true,i);buttons.appendChild(one);card.appendChild(buttons);g("Steps").appendChild(card);
 });render();
}
function download(name,data,type="application/json"){const url=URL.createObjectURL(new Blob([data],{type})),a=el("a");a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
g("LineSpeed").value=profile.speed??80;g("LineSpeed").onchange=()=>{profile.speed=number("agLineSpeed");save();};
g("LineStart").onclick=startLine;g("LinePause").onclick=stop;g("Stop").onclick=stop;
g("Select").onchange=()=>{queryAt=0;build();};g("Name").onchange=()=>{group().name=g("Name").value.trim().slice(0,40)||("动作组"+(index()+1));changed();populate();};
g("AddStep").onclick=()=>{if(group().steps.length>=16){notify("每组最多16步",true);return;}group().steps.push(DebugDefaults.step(4));changed();build();};
for(const [id,copy]of [["AddGroup",false],["CopyGroup",true]])g(id).onclick=()=>{if(profile.visibleGroups>=12){notify("最多12组",true);return;}const n=profile.visibleGroups++;profile.groups[n]=copy?JSON.parse(JSON.stringify(group())):{name:"动作组"+(n+1),steps:[],reviewed:false};if(copy)profile.groups[n].name+=" 副本";changed();populate();g("Select").value=String(n);queryAt=0;build();notify("已"+(copy?"复制为":"新增")+"动作组"+(n+1)+"，设备反馈共用，无需重新连接；编辑后下发当前组");};
g("Apply").onclick=()=>job(async check=>{await upload(check);notify("当前组已下发并核对，无需配置其余动作组");});g("Dry").onclick=()=>run(false);g("Run").onclick=()=>run(true);
g("ConfirmStep").onclick=async()=>{try{await command(26,M.control(5));}catch(e){notify(e.message,true);}};
g("Save").onclick=()=>{save();notify("动作草稿已保存到浏览器，可继续导出JSON");};g("Export").onclick=()=>download("xgx-action-groups.json",JSON.stringify(profile,null,2));
g("Import").onchange=()=>job(async check=>{const file=g("Import").files[0];if(!file)return;if(file.size>1000000)throw Error("文件过大");const next=structural(JSON.parse(await file.text()));check();profile=next;save();populate();notify("动作草稿已导入，运行时将重新下发当前组");});
for(const id of [5,6])g("Ppr"+id).onchange=()=>{profile.ppr[id]=number("agPpr"+id);profile.pprConfirmed=false;changed();g("PprStatus").textContent="参数已修改，请核对后确认";};
g("ConfirmPpr").onclick=()=>{try{for(const id of [5,6]){const value=number("agPpr"+id);if(!Number.isInteger(value)||value<=0)throw Error("每转脉冲数应为正整数");profile.ppr[id]=value;}profile.pprConfirmed=true;changed();g("PprStatus").textContent="已确认换算参数";}catch(e){notify(e.message,true);}};
for(const button of document.querySelectorAll("[data-view]"))button.onclick=()=>selectView(button.dataset.view);
function invalidateGimbal(){let count=0;for(const group of profile.groups)for(const step of group.steps)if([2,6].includes(step.type)){if(!step.needsZeroTeach)count++;step.needsZeroTeach=true;}if(count){save();build();log("云台零点改变，"+count+"个云台步骤需要重新示教");}}
window.XgxGroups={receive,render,reset,locked,interrupt:cancel,beforeDisconnect,startLine,invalidateGimbal};
for(const [id,name]of [["4","5号龙门架"],["5","6号龙门架"],["dm","DM云台"],["servo7","7号转盘"],["gripper","SG90夹爪 · 无反馈"]]){const card=el("div");card.appendChild(el("small",name));card.appendChild(el("strong","—"));card.appendChild(el("small","离线"));g("Feedback").appendChild(card);feedback.set(id,card);}
populate();selectView(location.hash==="#groups"?"groupsView":"manualView");refreshButtons();
setInterval(async()=>{
 if(!supported()||busy||actionBusy||pending.size)return;
 const now=performance.now();try{
  if((active()||launching)&&state.mode!==3&&now-lastBeat>=500){lastBeat=now;await send(26,M.control(4));}
  else if(!locked()&&state.queriedGroup!==index()&&now-queryAt>=500){queryAt=now;await send(26,M.control(11,{group:index()}));}
 }catch(e){log("动作组通信："+e.message);}
},100);
window.addEventListener("beforeunload",()=>{cancel();if(writer&&(active()||snapshot?.vision))void send(26,M.control(0)).catch(()=>{});});
})();
