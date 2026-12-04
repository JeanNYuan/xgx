/* Read-only monitor of existing F407 telemetry. Never sends serial commands. */
(function(){
"use strict";
const panel=document.createElement("section");panel.id="visionData";panel.className="panel";
panel.innerHTML=`<style>
#visionData .vm-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:12px;margin:16px 0}
#visionData .vm-item{background:#0d1521;border:1px solid #263346;border-radius:9px;padding:14px}
#visionData .vm-item small{display:block;color:#94a4b9;margin-bottom:7px}#visionData .vm-item strong{font-size:22px;font-variant-numeric:tabular-nums}
#visionData pre{white-space:pre-wrap;overflow-wrap:anywhere;background:#0d1521;padding:14px;border-radius:8px;color:#b8d5e7}
#visionData .vm-chart{width:100%;height:210px;display:block;background:#0b121d;border:1px solid #263346;border-radius:8px}
#visionData .vm-bottom{display:flex;flex-wrap:wrap;justify-content:space-between;gap:12px;margin-top:12px}
</style>
<div class="panel-head"><h2>视觉实时数据 · 电控接收端</h2><strong id="vmLink">等待串口连接</strong></div>
<p class="hint">物块K230 → USART2 → F407解析 → USART1 → 本页。显示电控实际收到的有效视觉字段；这是数据监视，不是视频画面。仅打开本页不会切换视觉阶段或启动运动。</p>
<div class="vm-grid">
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
<div class="vm-grid">
<div class="vm-item"><small>巡线K230 · USART3</small><strong id="vmLineLink">—</strong></div>
<div class="vm-item"><small>巡线帧累计</small><strong id="vmLineFrames">—</strong></div>
<div class="vm-item"><small>巡线 error 原值</small><strong id="vmLineError">—</strong></div>
<div class="vm-item"><small>巡线 steer 原值</small><strong id="vmLineSteer">—</strong></div>
</div>`;
const anchor=document.querySelector(".control-modes");anchor.parentElement.insertBefore(panel,anchor);
const el=id=>document.getElementById(id),now=()=>performance.now();
let latest=null,baseData=null,receivedAt=0,baseAt=0,rate=0,lastCount=null,lastTick=0,recording=true,history=[],rows=[];
const colors={82:"红色 R",71:"绿色 G",66:"蓝色 B",63:"未识别 ?"};
const stateNames={0:"兼容状态",1:"跟踪，未对准",2:"目标就绪",8:"目标丢失",9:"兼容状态"};
function set(id,value){el(id).textContent=value;}
function age(){return latest?latest.blockAge+Math.max(0,now()-receivedAt):Infinity;}
function visionLive(){return !!writer&&!!fresh()&&!!latest&&now()-receivedAt<1200&&latest.blockFrames>0&&age()<500;}
function targetValid(){return visionLive()&&[82,71,66].includes(latest.blockColor)&&[1,2].includes(latest.blockState);}
function render(){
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
 const lineAge=latest?latest.lineAge+Math.max(0,now()-receivedAt):Infinity;
 set("vmLineLink",!packetFresh?"等待状态":!latest.lineFrames?"等待首帧":lineAge<500?"数据在线":"数据超时");
 set("vmLineFrames",packetFresh?latest.lineFrames:"—");
 const lineFresh=linked&&baseData&&now()-baseAt<1200;
 set("vmLineError",lineFresh?baseData.line.error:"—");set("vmLineSteer",lineFresh?baseData.line.steer:"—");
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
function base(s){baseData=s;baseAt=now();render();}
function reset(){latest=baseData=null;receivedAt=baseAt=0;rate=0;lastCount=null;lastTick=0;history=[];set("vmFields","等待本次连接的数据；已有记录可导出。");render();draw();}
el("vmPause").onclick=()=>{recording=!recording;el("vmPause").textContent=recording?"暂停记录":"继续记录（实时值仍更新）";};
el("vmClear").onclick=()=>{rows=[];history=[];render();draw();};
el("vmExport").onclick=()=>{
 if(!rows.length)return;
 const keys=["utc","mcu_ms","phase","color","dx","dy","deg_x100","aligned","state","frames","age_ms","valid"];
 const csv="\ufeff"+keys.join(",")+"\r\n"+rows.map(r=>keys.map(k=>r[k]).join(",")).join("\r\n");
 const url=URL.createObjectURL(new Blob([csv],{type:"text/csv;charset=utf-8"})),a=document.createElement("a");a.href=url;a.download="xgx-vision-"+Date.now()+".csv";a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};
window.XgxVisionMonitor={receive,base,reset};setInterval(()=>{render();draw();},250);render();
if(location.hash==="#vision-data")panel.scrollIntoView({block:"start"});
})();
