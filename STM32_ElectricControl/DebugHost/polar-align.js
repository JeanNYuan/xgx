/* Manual-only UI, using the existing K230 PHASE/P protocol unchanged. */
(function(){
"use strict";
const el=id=>document.getElementById(id),KEY="xgx-vision-coarse-v1";
const panel=document.createElement("div");panel.id="visionAlign";panel.className="tab";
panel.innerHTML=`<h3>视觉对准调试 · 云台＋6号伸缩</h3>
<p class="hint">独立调试：不抓取、不松爪、不自动巡线。先停车并粗定位，再按颜色微调；5号高度保持不变。沿用物块K230现有指令。</p>
<div class="actions"><button id="paEnter" class="primary">进入手动调试 · 停车</button><button id="paStop" class="danger">停止机构并保持</button></div>
<p id="paStatus" class="hint" role="status">等待ROBOT_VISION_DEBUG调试固件回读。</p>
<details open><summary>① 粗定位：每个轴分别操作</summary>
<div class="field-row"><label>云台目标 rad<input id="paCoarseQ" type="number" value="-1.63" min="-12.5" max="12.5" step="0.01"></label><label>速度上限 rad/s<input id="paSpeedQ" type="number" value="0.3" min="0.01" step="0.1"></label></div>
<button id="paMoveQ">云台到该位置</button>
<div class="field-row"><label>6号绝对脉冲<input id="paCoarseP" type="number" value="0" step="100"></label><label>5号观察高度 · 绝对脉冲<input id="paHeight" type="number" value="2000" step="100"></label></div>
<div class="actions"><button id="paMoveP">移动6号伸缩</button><button id="paMoveHeight">设置5号观察高度</button></div>
<div class="field-row"><label>预置位置<select id="paPreset"><option value="left">左侧</option><option value="middle">中间</option><option value="right">右侧</option></select></label><button id="paSavePose">记录当前姿态</button><button id="paLoadPose">填入已记录姿态</button></div>
<p class="hint">预置仅填入目标，不同时移动多轴。确认机械避让后，逐轴操作。到观察位停稳后，再启动下面的视觉纠偏。</p></details>
<details open><summary>② 颜色与纠偏参数</summary>
<div class="field-row"><label>目标类型<select id="paTargetKind"><option value="2">物块</option><option value="4">圆环</option></select></label><label>目标颜色<select id="paColor"><option value="R">红色</option><option value="G">绿色</option><option value="B">蓝色</option></select></label><label>云台增益 rad/px<input id="paQ" type="number" value="-0.001" step="0.0001"></label><label>6号增益 pulse/px<input id="paP" type="number" value="2" step="0.5"></label></div>
<div class="field-row"><label>单步转角上限 rad<input id="paMaxQ" type="number" value="0.02" min="0.001" max="0.05" step="0.005"></label><label>单步伸缩上限 pulse<input id="paMaxP" type="number" value="100" min="1" max="500" step="10"></label></div>
<p class="hint">试调初值：偏右→云台更负；偏上→6号脉冲增加。方向不对先停止，再反转对应增益符号。首次先试“只微调一次”，确认误差减小后再连续对准。</p>
<div class="actions"><button id="paRead">读取参数</button><button id="paApply">应用参数</button><button id="paObserve" class="primary">只开启识别 · 机构不动</button><button id="paOnce">只微调一次</button><button id="paStart" class="primary">连续自动对准</button></div>
<p id="paParams" class="hint">等待设备参数</p></details>
<canvas id="paChart" width="640" height="220" style="display:block;width:100%;height:180px;background:#0b121d;border:1px solid #263346;border-radius:8px;margin-top:14px" aria-label="最近30秒视觉偏差，青色dx，黄色dy"></canvas>
<p id="paImage" class="hint">等待画面偏差；青色dx，黄色dy，目标为0。</p>
<p class="hint">当前准星(160,150)。最多微调15秒、累计约20°和1000脉冲；超过后停止，请重新粗定位。丢失目标停止运动；视觉断流500ms或网页心跳断开2秒退出。云台防绕线保护始终有效。</p>`;
el("gimbal").parentElement.appendChild(panel);
const tab=document.createElement("button");tab.dataset.tab="visionAlign";tab.textContent="视觉调试";el("tabs").appendChild(tab);
tab.onclick=()=>{cancelDrive(true);for(const node of document.querySelectorAll("[data-tab],.tab"))node.classList.toggle("active",node===tab||node===panel);draw();};
let status=null,at=0,busy=false,heartbeatBusy=false,lastBeat=0,generation=0,history=[];
const supported=()=>!!fresh()&&!!status&&performance.now()-at<1200;
const active=()=>supported()&&[1,2,5].includes(status.state);
function packet(op){const p=new Uint8Array(32);p[0]=36;p[1]=op;return p;}
function reset(){generation++;status=null;at=0;busy=false;heartbeatBusy=false;history=[];render();}
function fill(){if(!supported())return;for(const [id,x]of [["paQ",status.q],["paP",status.p],["paMaxQ",status.maxQ],["paMaxP",status.maxP]])el(id).value=x;}
function render(){
 const ok=supported(),running=active(),manual=ok&&controlSnapshot?.mode===0&&!window.XgxGroups?.locked(),locked=!!snapshot?.latched;
 el("paEnter").disabled=!ok||busy||locked;el("paStop").disabled=!writer||!ok;
 for(const id of ["paMoveQ","paMoveP","paMoveHeight","paLoadPose","paApply","paObserve","paOnce","paStart"])el(id).disabled=!ok||busy||running||!manual||locked;
 for(const id of ["paRead","paSavePose"])el(id).disabled=!ok||busy;
 for(const id of ["paTargetKind","paColor","paQ","paP","paMaxQ","paMaxP"])el(id).disabled=running||busy;
 if(!ok){el("paStatus").textContent=!writer?"请先连接USART1调试串口，115200 8N1。":!fresh()?"串口已打开，等待F407有效反馈；确认CPU正在运行。":"尚未收到视觉调试能力回读：需ROBOT_VISION_DEBUG固件，正式ROBOT_MISSION未启用此功能。";return;}
 const states=["待命","视觉微调中","已对准，保持位置","已停止","单次微调完成，等待下一次操作","只识别，不自动纠偏"];
 const faults=["","电机反馈过期/失能/云台保护","5号高度改变","视觉断流或阶段未确认","坐标无效","机构未到位或执行超时","云台/脉冲目标越界","命令提交失败","网页心跳中断","超出本次微调范围或时间"];
 el("paStatus").textContent=states[status.state]+(status.fault?" · "+faults[status.fault]:"")+" · 微调"+status.moves+"次 · 云台"+status.actualQ.toFixed(4)+"rad · 6号"+Math.round(status.actualP)+"pulse";
 el("paParams").textContent="设备回读：云台增益"+status.q.toFixed(5)+"rad/px，6号增益"+status.p.toFixed(2)+"pulse/px；步长上限"+status.maxQ.toFixed(3)+"rad / "+status.maxP+"pulse。参数存RAM，复位恢复初值。";
 el("paImage").textContent="视觉阶段"+status.phase+" · 目标"+String.fromCharCode(status.color||63)+" · "+(status.imageState===8?"本帧丢失":"状态"+status.imageState)+" · dx="+status.dx+" dy="+status.dy+"px · 帧"+status.frames+" · 数据年龄"+status.age+"ms";
}
function draw(){
 const canvas=el("paChart"),c=canvas.getContext("2d");if(!c)return;
 const w=canvas.width,h=canvas.height,now=performance.now();c.clearRect(0,0,w,h);c.font="12px sans-serif";
 for(const v of [-160,-80,0,80,160]){const y=20+(160-v)/320*(h-40);c.strokeStyle=v?"#263346":"#52647a";c.beginPath();c.moveTo(36,y);c.lineTo(w-10,y);c.stroke();c.fillStyle="#94a4b9";c.fillText(v,3,y+4);}
 for(const [key,color]of [["dx","#56dac4"],["dy","#ffd479"]]){c.strokeStyle=color;c.beginPath();let pen=false;for(const s of history){if(s.lost){pen=false;continue;}const x=36+(s.time-(now-30000))/30000*(w-46),y=20+(160-Math.max(-160,Math.min(160,s[key])))/320*(h-40);if(x<36)continue;if(pen)c.lineTo(x,y);else c.moveTo(x,y);pen=true;}c.stroke();}
 c.fillStyle="#94a4b9";c.fillText("−30s",36,h-3);c.fillText("现在",w-40,h-3);
}
function receive(payload){
 if(payload.length!==84)throw Error("视觉调试状态长度不符");const v=new DataView(payload.buffer,payload.byteOffset,payload.byteLength),u=o=>v.getUint32(o,true),f=o=>v.getFloat32(o,true);
 if(u(0)!==1)throw Error("视觉调试状态版本不符");
 const next={state:u(8),fault:u(12),moves:u(20),q:f(24),p:f(28),maxQ:f(32),maxP:f(36),dx:v.getInt32(48,true),dy:v.getInt32(52,true),frames:u(56),age:u(60),actualQ:f(64),actualP:f(68),color:u(72),imageState:u(76),phase:u(80)};
 const first=!status;if(next.fault&&next.fault!==status?.fault)notify("视觉调试停止："+next.fault+"，详见视觉调试页。",true);
 status=next;at=performance.now();history.push({time:at,dx:next.dx,dy:next.dy,lost:next.age>=500||next.imageState===8});history=history.filter(s=>at-s.time<30000);
 if(first)fill();render();draw();
}
async function job(fn){if(busy)return;const token=++generation;const check=()=>{if(token!==generation||!fresh())throw Error("操作已取消或反馈断开");};busy=true;render();try{await fn(check);}catch(e){if(token===generation){notify(e.message,true);log(e.message);}}finally{busy=false;render();}}
el("paEnter").onclick=()=>job(async check=>{await send(32,{controlMode:0});check();notify("已请求手动停车，待控制来源回读为手动后可粗定位。");});
el("paStop").onclick=async()=>{generation++;window.XgxAutoEnable?.cancel();busy=false;render();try{await send(36,packet(3));notify("已停止调试机构，保持力矩；不会自动继续整车流程。");}catch(e){notify(e.message,true);}};
el("paRead").onclick=()=>job(async check=>{await send(36,packet(0));check();fill();});
el("paApply").onclick=()=>job(async check=>{const p=packet(1),v=new DataView(p.buffer);["paQ","paP","paMaxQ","paMaxP"].forEach((id,i)=>{const x=Number(el(id).value);if(!el(id).value.trim()||!Number.isFinite(x))throw Error("请填写有效参数");v.setFloat32(8+4*i,x,true);});await send(36,p);check();notify("参数已接受，请核对下方设备回读。");});
function start(single){return job(async check=>{
 check();await window.XgxAutoEnable.group([{type:2},{type:1,device:5},{type:1,device:6}],send,check);check();
 const p=packet(single?5:2);p[2]=el("paColor").value.charCodeAt(0);p[3]=Number(el("paTargetKind").value);await send(36,p);check();lastBeat=performance.now();notify(single?"等待选定颜色的一帧偏差，只修正一次，不抓取。":"已启动连续视觉对准，底盘和5号保持停止，不抓取。");
});}
el("paObserve").onclick=()=>job(async check=>{
 const p=packet(6);p[2]=el("paColor").value.charCodeAt(0);p[3]=Number(el("paTargetKind").value);
 await send(36,p);check();lastBeat=performance.now();notify("已请求只开启识别；不使能、不移动机构。查看视觉实时数据中的颜色、dx/dy及帧数。");
});
el("paOnce").onclick=()=>start(true);el("paStart").onclick=()=>start(false);
el("paMoveQ").onclick=()=>job(async check=>{await act(6,{position:number("paCoarseQ"),velocity:number("paSpeedQ")});check();});
for(const [button,id,address]of [["paMoveP","paCoarseP",6],["paMoveHeight","paHeight",5]])el(button).onclick=()=>job(async check=>{const pulses=number(id);if(!Number.isInteger(pulses))throw Error("脉冲必须是整数");await window.XgxAutoEnable.group([{type:1,device:address}],send,check);check();await send(4,{address,pulses,rpm:60,acc:100});check();});
el("paSavePose").onclick=()=>{try{if(!supported()||!snapshot.dm.online||snapshot.dm.age>=500)throw Error("等待云台反馈");if(Math.abs(snapshot.dm.speed)>.08)throw Error("请先等云台停稳再记录姿态");for(const i of [4,5])if(!snapshot.motors[i].online||snapshot.motors[i].age>=1200||Math.abs(snapshot.motors[i].speed)>1)throw Error("请等5/6号在线并停稳");const data=JSON.parse(localStorage.getItem(KEY)||"{}");data[el("paPreset").value]={q:snapshot.dm.position,p:Math.round(snapshot.motors[5].position*3200/360),z:Math.round(snapshot.motors[4].position*3200/360)};localStorage.setItem(KEY,JSON.stringify(data));notify("当前姿态已记录到浏览器，未发送运动指令。");}catch(e){notify(e.message,true);}};
el("paLoadPose").onclick=()=>{try{const s=JSON.parse(localStorage.getItem(KEY)||"{}")[el("paPreset").value];if(!s)throw Error("此位置尚未记录");el("paCoarseQ").value=s.q.toFixed(4);el("paCoarseP").value=s.p;el("paHeight").value=s.z;notify("已填入预置，机构未运动；请逐轴操作。");}catch(e){notify(e.message,true);}};
setInterval(async()=>{render();if(!active()||busy||heartbeatBusy||pending.size||performance.now()-lastBeat<500)return;heartbeatBusy=true;lastBeat=performance.now();try{await send(36,packet(4));}catch(e){log("视觉调试心跳："+e.message);}finally{heartbeatBusy=false;}},250);
window.XgxPolarAlign={receive,reset,supported};render();
if(location.hash==="#vision-align"){document.querySelector('[data-view="manualView"]')?.click();tab.click();}
})();
