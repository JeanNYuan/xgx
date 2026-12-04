/* Passive telemetry monitor; explicit camera-start button sends RUN without arming chassis motion. */
(function(){
"use strict";
const panel=document.createElement("section");panel.id="visionData";panel.className="panel";
panel.innerHTML=`<style>
#visionData .vm-cameras{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:24px}#visionData .vm-camera{min-width:0} @media(max-width:1100px){#visionData .vm-cameras{grid-template-columns:1fr}}
#visionData .vm-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:12px;margin:16px 0}
#visionData .vm-item{background:#0d1521;border:1px solid #263346;border-radius:9px;padding:14px}
#visionData .vm-item small{display:block;color:#94a4b9;margin-bottom:7px}#visionData .vm-item strong{font-size:22px;font-variant-numeric:tabular-nums}
#visionData pre{white-space:pre-wrap;overflow-wrap:anywhere;background:#0d1521;padding:14px;border-radius:8px;color:#b8d5e7}
#visionData .vm-chart{width:100%;height:210px;display:block;background:#0b121d;border:1px solid #263346;border-radius:8px}
#visionData .vm-bottom{display:flex;flex-wrap:wrap;justify-content:space-between;gap:12px;margin-top:12px}
</style>
<div class="panel-head"><h2>视觉实时数据 · 电控接收端</h2><strong id="vmLink">等待串口连接</strong></div>
<p class="hint">两路同时监视：物块/色环K230 → USART2，巡线K230 → USART3；F407解析后经USART1回传本页。显示电控实际收到的有效视觉字段；这是数据监视，不是视频画面。仅打开本页不会切换视觉阶段或启动运动。</p>
<div class="vm-cameras"><div class="vm-camera"><h3>物块 / 色环视觉 · USART2</h3><div class="vm-grid">
<div class="vm-item"><small>目标颜色 / 类型</small><strong id="vmColor">—</strong></div>
<div class="vm-item"><small>视觉阶段</small><strong id="vmPhase">—</strong></div>
<div class="vm-item"><small>dx · px</small><strong id="vmDx">—</strong></div>
<div class="vm-item"><small>dy · px</small><strong id="vmDy">—</strong></div>
<div class="vm-item"><small>偏角 · °</small><strong id="vmAngle">—</strong></div>
<div class="vm-item"><small>视觉对准标记 aligned</small><strong id="vmAligned">—</strong></div>
<div class="vm-item"><small>目标状态 state</small><strong id="vmState">—</strong></div>
<div class="vm-item"><small>有效视觉帧累计</small><strong id="vmFrames">—</strong></div>
<div class="vm-item"><small>距视觉最新帧</small><strong id="vmAge">—</strong></div>
<div class="vm-item"><small>接收帧率 · 由计数估算</small><strong id="vmRate">—</strong></div>
</div>
<p id="vmValidity" class="hint">等待F407视觉回传。普通ROBOT_MISSION / ZDT42_VISION可只读监视；主动云台微调才需要ROBOT_VISION_DEBUG。</p>
<canvas id="vmChart" class="vm-chart" width="1000" height="250" aria-label="视觉偏差曲线，青色dx、黄色dy"></canvas>
<div class="vm-bottom"><span class="hint">最近30秒：青色dx，黄色dy；目标丢失或数据过期时断开曲线。目标为0，容差参考dx±6、dy±8px。</span>
<div class="actions"><button id="vmPause">暂停记录</button><button id="vmExport">导出视觉CSV</button><button id="vmClear">清空记录</button></div></div>
<details><summary>查看字段摘要</summary><pre id="vmFields">等待数据</pre><p class="hint">这里是F407回传的解析字段，不冒充K230原始串口字符串。上位机约5Hz取样；帧累计可用于判断实际接收频率。aligned只表示视觉对准标记，不代表夹爪已抓牢。</p></details>
</div><div class="vm-camera"><h3>巡线视觉 · USART3</h3><div class="actions"><button id="vmLineStart">只开启巡线数据流 · 底盘不动</button></div><p class="hint">先返回手动停车。此按钮只让F407向巡线K230发送$RUN，不启动底盘循迹；可以与物块“只识别”同时使用。</p><div class="vm-grid">
<div class="vm-item"><small>巡线K230 · USART3</small><strong id="vmLineLink">—</strong></div>
<div class="vm-item"><small>巡线帧累计</small><strong id="vmLineFrames">—</strong></div>
<div class="vm-item"><small>巡线 error 原值</small><strong id="vmLineError">—</strong></div>
<div class="vm-item"><small>F407 PID输出 steer（非视觉原始指令）</small><strong id="vmLineSteer">—</strong></div>
<div class="vm-item"><small>距巡线最新帧</small><strong id="vmLineAge">—</strong></div>
<div class="vm-item"><small>巡线接收帧率</small><strong id="vmLineRate">—</strong></div>
<div class="vm-item"><small>控制状态（与通信在线独立）</small><strong id="vmLineState">—</strong></div>
<div class="vm-item"><small>视觉序号 seq / 标志 flags</small><strong id="vmLineFlags">—</strong></div>
<div class="vm-item"><small>收到字节 / 坏帧</small><strong id="vmLineErrors">—</strong></div>
</div>
<p class="hint" id="vmLineValidity">巡线视觉是否有新数据与底盘是否正在循迹分别显示；手动停车仍可观察接收值。</p>
<canvas id="vmLineChart" class="vm-chart" width="1000" height="250" aria-label="巡线原始像素偏差曲线"></canvas>
<div class="vm-bottom"><span class="hint">青色：K230上报的像素偏差 error。丢线或断流处不连线。</span><button id="vmLineExport">导出巡线CSV</button></div>
<details><summary>巡线接收与控制字段</summary><pre id="vmLineFields">等待数据</pre></details></div></div>`;
const anchor=document.querySelector(".control-modes");anchor.parentElement.insertBefore(panel,anchor);
const el=id=>document.getElementById(id),now=()=>performance.now();
let latest=null,baseData=null,receivedAt=0,baseAt=0,rate=0,lastCount=null,lastTick=0,recording=true,history=[],rows=[];
let line=null,lineAt=0,lineRate=0,lineLastCount=null,lineLastTick=0,lineHistory=[],lineRows=[];
const lineNames=["待命","等待底盘","等待首帧","循迹","丢线","超时","路口","已暂停"];
const colors={82:"红色 R",71:"绿色 G",66:"蓝色 B",63:"未识别 ?"};
const stateNames={0:"兼容状态",1:"跟踪，未对准",2:"目标就绪",8:"目标丢失",9:"兼容状态"};
function set(id,value){el(id).textContent=value;}
function age(){return latest?latest.blockAge+Math.max(0,now()-receivedAt):Infinity;}
function visionLive(){return !!writer&&!!fresh()&&!!latest&&now()-receivedAt<1200&&latest.blockFrames>0&&age()<500;}
function targetValid(){return visionLive()&&[82,71,66].includes(latest.blockColor)&&[1,2].includes(latest.blockState);}
function render(){
 el("vmLineStart").disabled=!writer||!fresh()||!window.XgxPolarAlign?.supported();
 const linked=!!writer&&!!fresh(),packetFresh=linked&&latest&&now()-receivedAt<1200,live=visionLive(),valid=targetValid();
 const text=!writer?"串口未连接":!linked?"F407无新反馈":!latest?(baseData?.firmware===1?"当前ROBOT_CAN未提供物块视觉回传":"等待视觉状态包"):!packetFresh?"视觉状态回传超时":!latest.blockFrames?"等待视觉首帧":!live?"视觉数据断流":valid?"视觉在线 · 有目标":"视觉在线 · 当前无目标";
 set("vmLink",text);el("vmLink").style.color=live?"#56dac4":"#ffbc87";
 if(!packetFresh){for(const id of ["vmColor","vmPhase","vmDx","vmDy","vmAngle","vmAligned","vmState","vmFrames","vmAge","vmRate"])set(id,"—");}
 else{
  const s=latest,type=s.blockPhase>=4?"圆环":s.blockPhase>0?"物块":"待命";
  set("vmColor",(colors[s.blockColor]||String.fromCharCode(s.blockColor||63))+" / "+type);
  set("vmPhase",s.blockPhase);set("vmDx",s.dx);set("vmDy",s.dy);set("vmAngle",(s.deg/100).toFixed(2));
  set("vmAligned",s.aligned?"1 · 是":"0 · 否");set("vmState",s.blockState+" · "+(stateNames[s.blockState]||"未知"));
  set("vmFrames",s.blockFrames);set("vmAge",Math.round(age())+" ms");set("vmRate",live?rate.toFixed(1)+" fps":"0 fps");
 }
 set("vmValidity",!packetFresh?"等待串口及视觉状态回传。现有固件可监视；无需修改视觉指令。":!live?"没有新鲜视觉数据，屏幕中的旧数值不能用于运动判断。":!valid?"视觉通信仍在线，但本帧没有有效目标；dx/dy的0可能是丢失占位，不能当作已对准。":"当前偏差有效。dx负/正表示画面目标在准星左/右；dy沿用K230上报约定，正值表示目标在准星上方。微调方向需在设备上单步确认。");
 const rich=linked&&line&&now()-lineAt<1200;
 const ls=rich?line:packetFresh?{frames:latest.lineFrames,age:latest.lineAge,error:baseData?.line?.error,steer:baseData?.line?.steer,state:baseData?.line?.state}:null;
 const elapsed=now()-(rich?lineAt:receivedAt),la=ls?ls.age+Math.max(0,elapsed):Infinity;
 const lineLive=!!ls&&ls.frames>0&&la<500;
 set("vmLineLink",!linked?"等待连接":!ls?"等待状态":!ls.frames?"等待首帧":lineLive?"数据在线":"数据超时");
 set("vmLineFrames",ls?ls.frames:"—");set("vmLineAge",ls?Math.round(la)+" ms":"—");
 set("vmLineRate",lineLive?lineRate.toFixed(1)+" fps":"0 fps");
 set("vmLineState",ls?lineNames[ls.state]??ls.state??"—":"—");
 const lineFresh=linked&&baseData&&now()-baseAt<1200;
 set("vmLineError",rich?line.error:lineFresh?baseData.line.error:"—");set("vmLineSteer",rich?line.steer:lineFresh?baseData.line.steer:"—");
 set("vmLineFlags",rich?line.seq+" / 0x"+line.flags.toString(16):"等待巡线诊断包");
 set("vmLineErrors",rich?line.bytes+" / "+line.bad:"等待巡线诊断包");
 set("vmLineValidity",!lineLive?"巡线没有新鲜数据，旧偏差不能用于判断当前方向。":rich&&(line.flags&2)?"巡线通信在线；视觉标记丢线，当前error不可当作有效线位置。":"巡线通信在线；底盘控制状态独立显示，停车不会被误判为相机离线。");
 el("vmLineExport").disabled=lineRows.length===0;
 el("vmExport").disabled=rows.length===0;
}
function draw(){
 const canvas=el("vmChart"),c=canvas.getContext("2d");if(!c)return;
 const w=canvas.width,h=canvas.height,t=now();c.clearRect(0,0,w,h);c.font="13px sans-serif";
 for(const value of [-160,-80,0,80,160]){const y=20+(160-value)/320*(h-42);c.strokeStyle=value?"#263346":"#556c81";c.beginPath();c.moveTo(45,y);c.lineTo(w-12,y);c.stroke();c.fillStyle="#94a4b9";c.fillText(value,4,y+4);}
 for(const [key,color]of [["dx","#56dac4"],["dy","#ffd479"]]){c.strokeStyle=color;c.lineWidth=2;c.beginPath();let pen=false;for(const s of history){const x=45+(s.time-(t-30000))/30000*(w-57);if(x<45)continue;if(!s.valid){pen=false;continue;}const y=20+(160-Math.max(-160,Math.min(160,s[key])))/320*(h-42);if(pen)c.lineTo(x,y);else c.moveTo(x,y);pen=true;}c.stroke();}
 c.fillStyle="#94a4b9";c.fillText("−30s",45,h-4);c.fillText("现在",w-43,h-4);
}
function receive(payload){
 const s=MissionProtocol.telemetry(payload),t=now();
 if(lastCount!==null&&s.blockFrames>=lastCount&&s.time>lastTick)rate=(s.blockFrames-lastCount)*1000/(s.time-lastTick);
 else rate=0;
 lastCount=s.blockFrames;lastTick=s.time;latest=s;receivedAt=t;
 set("vmFields",JSON.stringify({mcu_ms:s.time,phase:s.blockPhase,color:String.fromCharCode(s.blockColor||63),dx:s.dx,dy:s.dy,deg_x100:s.deg,aligned:s.aligned,state:s.blockState,frames:s.blockFrames,age_ms:s.blockAge},null,2));
 if(recording){
  const valid=s.blockFrames>0&&s.blockAge<500&&[82,71,66].includes(s.blockColor)&&[1,2].includes(s.blockState);
  history.push({time:t,dx:s.dx,dy:s.dy,valid});history=history.filter(r=>t-r.time<30000);
  rows.push({utc:new Date().toISOString(),mcu_ms:s.time,phase:s.blockPhase,color:String.fromCharCode(s.blockColor||63),dx:s.dx,dy:s.dy,deg_x100:s.deg,aligned:s.aligned,state:s.blockState,frames:s.blockFrames,age_ms:s.blockAge,valid:valid?1:0});
  if(rows.length>5000)rows.shift();
 }
 render();draw();
}
function drawLine(){
 const canvas=el("vmLineChart"),c=canvas.getContext("2d");if(!c)return;
 const w=canvas.width,h=canvas.height,t=now();c.clearRect(0,0,w,h);c.font="13px sans-serif";
 for(const value of [-320,-160,0,160,320]){const y=20+(320-value)/640*(h-42);c.strokeStyle=value?"#263346":"#556c81";c.beginPath();c.moveTo(45,y);c.lineTo(w-12,y);c.stroke();c.fillStyle="#94a4b9";c.fillText(value,4,y+4);}
 c.strokeStyle="#56dac4";c.lineWidth=2;c.beginPath();let pen=false;
 for(const s of lineHistory){const x=45+(s.time-(t-30000))/30000*(w-57);if(x<45)continue;if(!s.valid){pen=false;continue;}const y=20+(320-Math.max(-320,Math.min(320,s.error)))/640*(h-42);if(pen)c.lineTo(x,y);else c.moveTo(x,y);pen=true;}c.stroke();
 c.fillStyle="#94a4b9";c.fillText("−30s",45,h-4);c.fillText("现在",w-43,h-4);
}
function receiveLine(p){
 if(p.length!==80)throw Error("巡线状态长度不匹配");const v=new DataView(p.buffer,p.byteOffset,p.byteLength),u=o=>v.getUint32(o,true);
 if(u(0)!==1)throw Error("巡线状态版本不匹配");
 const names=["state","error","steer","frames","age","seq","flags","crosses","bytes","bad","rxErrors","txErrors","runTx","pidUpdates","commandErrors"],s={time:u(4)};
 names.forEach((key,i)=>s[key]=["error","steer"].includes(key)?v.getInt32(8+i*4,true):u(8+i*4));
 s.vx=v.getFloat32(68,true);s.vy=v.getFloat32(72,true);s.omega=v.getFloat32(76,true);
 lineRate=lineLastCount!==null&&s.frames>=lineLastCount&&s.time>lineLastTick?(s.frames-lineLastCount)*1000/(s.time-lineLastTick):0;
 lineLastCount=s.frames;lineLastTick=s.time;line=s;lineAt=now();
 set("vmLineFields",JSON.stringify(s,null,2));
 if(recording){const valid=s.frames>0&&s.age<500&&!(s.flags&2);lineHistory.push({time:lineAt,error:s.error,valid});lineHistory=lineHistory.filter(r=>lineAt-r.time<30000);lineRows.push({utc:new Date().toISOString(),...s,valid:valid?1:0});if(lineRows.length>5000)lineRows.shift();}
 render();drawLine();
}
function base(s){baseData=s;baseAt=now();render();}
function reset(){line=null;lineAt=0;lineRate=0;lineLastCount=null;lineLastTick=0;lineHistory=[];set("vmLineFields","等待数据");latest=baseData=null;receivedAt=baseAt=0;rate=0;lastCount=null;lastTick=0;history=[];set("vmFields","等待本次连接的数据；已有记录可导出。");render();draw();}
el("vmPause").onclick=()=>{recording=!recording;el("vmPause").textContent=recording?"暂停记录":"继续记录（实时值仍更新）";};
el("vmClear").onclick=()=>{rows=[];history=[];lineRows=[];lineHistory=[];render();draw();drawLine();};
el("vmExport").onclick=()=>{
 if(!rows.length)return;
 const keys=["utc","mcu_ms","phase","color","dx","dy","deg_x100","aligned","state","frames","age_ms","valid"];
 const csv="\ufeff"+keys.join(",")+"\r\n"+rows.map(r=>keys.map(k=>r[k]).join(",")).join("\r\n");
 const url=URL.createObjectURL(new Blob([csv],{type:"text/csv;charset=utf-8"})),a=document.createElement("a");a.href=url;a.download="xgx-vision-"+Date.now()+".csv";a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};
el("vmLineExport").onclick=()=>{
 if(!lineRows.length)return;const keys=Object.keys(lineRows[0]);const csv="\ufeff"+keys.join(",")+"\r\n"+lineRows.map(r=>keys.map(k=>r[k]).join(",")).join("\r\n");
 const url=URL.createObjectURL(new Blob([csv],{type:"text/csv;charset=utf-8"})),a=document.createElement("a");a.href=url;a.download="xgx-line-"+Date.now()+".csv";a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};
el("vmLineStart").onclick=async()=>{
 try{const p=new Uint8Array(32);p[0]=36;p[1]=7;await send(36,p);notify("已发送巡线$RUN，底盘不启动；观察帧数是否增加。K230尚未启动完成时可稍后再点一次。");}
 catch(e){notify(e.message,true);log(e.message);}
};
window.XgxVisionMonitor={receive,receiveLine,base,reset};setInterval(()=>{render();draw();drawLine();},250);render();
if(location.hash==="#vision-data")panel.scrollIntoView({block:"start"});
})();
