/* RESERVED: not in the Keil source list, main loop, command dispatcher or HTML entry.
 * Enable only after the user requests integration and physical sign checks. */
(function(){
"use strict";
const panel=document.createElement("section");panel.className="panel";
panel.innerHTML=`<h3>旋转后视觉对准 · 底盘固定</h3>
<p class="hint">先用单机构按钮粗定位，让物块进入画面，保持5号高度不变，再选择物块颜色启动。此模式只微调DM和6号，不抓取、不转动转盘。无需先标定毫米半径。</p>
<div class="field-row"><label>目标颜色<select id="paColor"><option value="R">红</option><option value="G">绿</option><option value="B">蓝</option></select></label>
<label>水平增益 rad/px<input id="paQ" type="number" value="-0.001" step="0.0001"></label>
<label>前后增益 pulse/px<input id="paP" type="number" value="2" step="0.5"></label></div>
<div class="field-row"><label>单次转角上限 rad<input id="paMaxQ" type="number" value="0.02" min="0.001" max="0.05" step="0.005"></label>
<label>单次伸缩上限 pulse<input id="paMaxP" type="number" value="100" min="1" max="500" step="10"></label></div>
<p class="hint">初值：物块偏右 → 云台数值更负；物块偏上 → 6号脉冲增加。方向不对先停止，再反转对应增益符号。底盘不参与纠偏。试调初值需要实机确认。</p>
<div class="actions"><button id="paRead">读取参数</button><button id="paApply">应用增益</button><button id="paStart" class="primary">启动视觉微调</button><button id="paStop" class="danger">停止并保持</button></div>
<p id="paStatus" class="hint" role="status">等待新固件的视觉对准状态。</p>
<p class="hint">每次微调最多15秒、累计约20°及1000脉冲，超过后停止，请重新粗定位。上位机断连2秒停止；丢失目标停止运动，反馈中断则退出。</p>`;
document.getElementById("gimbal").appendChild(panel);
const el=id=>document.getElementById(id);
let status=null,at=0,busy=false,heartbeatBusy=false,lastBeat=0;
const live=()=>!!fresh()&&status&&performance.now()-at<1200;
function packet(op){const p=new Uint8Array(32);p[0]=36;p[1]=op;return p;}
function reset(){status=null;at=0;busy=false;heartbeatBusy=false;render();}
function render(){
 const ok=!!live(),active=ok&&[1,2].includes(status.state),manual=ok&&!!controlSnapshot&&controlSnapshot.mode!==2&&!window.XgxGroups?.locked();
 for(const id of ["paRead","paApply","paStart"])el(id).disabled=!ok||busy||(id!=="paRead"&&(!manual||active||snapshot?.latched));
 el("paStop").disabled=!writer||busy;
 if(!ok){el("paStatus").textContent="等待支持旋转后视觉对准的新固件回读。";return;}
 const states=["待命：请先粗定位","视觉微调中","已连续对准，保持位置","已停止"];
 const faults=["","电机反馈过期、失能或云台保护","5号高度发生改变","视觉串口断流/阶段切换未确认","坐标无效","机构未到位或执行超时","超出云台范围/脉冲范围","命令未能提交","上位机心跳中断","超出本次微调时间或行程，请重新粗定位"];
 el("paStatus").textContent=states[status.state]+(status.fault?" · "+faults[status.fault]:"")+" · dx="+status.dx+" dy="+status.dy+" px · 微调"+status.moves+"次 · 设备增益 "+status.q.toFixed(5)+" rad/px，"+status.p.toFixed(2)+" pulse/px";
}
function receive(payload){
 if(payload.length!==64)throw Error("视觉微调状态长度不符");
 const v=new DataView(payload.buffer,payload.byteOffset,payload.byteLength);
 if(v.getUint32(0,true)!==1)throw Error("视觉微调状态版本不符");
 const next={state:v.getUint32(8,true),fault:v.getUint32(12,true),moves:v.getUint32(20,true),q:v.getFloat32(24,true),p:v.getFloat32(28,true),maxQ:v.getFloat32(32,true),maxP:v.getFloat32(36,true),dx:v.getInt32(48,true),dy:v.getInt32(52,true)};
 if(next.fault&&next.fault!==status?.fault)notify("旋转后视觉对准已停止，见云台页诊断。",true);
 status=next;at=performance.now();render();
}
async function job(fn){if(busy)return;busy=true;render();try{await fn();}catch(e){notify(e.message,true);log(e.message);}finally{busy=false;render();}}
el("paRead").onclick=()=>job(async()=>{await send(36,packet(0));for(const [id,value]of [["paQ",status.q],["paP",status.p],["paMaxQ",status.maxQ],["paMaxP",status.maxP]])el(id).value=value;});
el("paApply").onclick=()=>job(async()=>{
 const p=packet(1),v=new DataView(p.buffer);
 ["paQ","paP","paMaxQ","paMaxP"].forEach((id,i)=>{const x=Number(el(id).value);if(!Number.isFinite(x))throw Error("参数必须是有效数字");v.setFloat32(8+4*i,x,true);});
 await send(36,p);notify("视觉增益已应用；参数存RAM，复位恢复试调初值。");
});
el("paStart").onclick=()=>job(async()=>{
 if(!live())throw Error("等待状态回读");
 await send(32,{controlMode:0});
 await window.XgxAutoEnable.group([{type:2},{type:1,device:5},{type:1,device:6}],send,()=>{if(!fresh())throw Error("反馈断开，未启动");});
 const p=packet(2);p[2]=el("paColor").value.charCodeAt(0);await send(36,p);lastBeat=performance.now();
 notify("已启动选定颜色的视觉微调，底盘和5号保持停止；不会自动抓取。");
});
el("paStop").onclick=()=>job(async()=>{await send(36,packet(3));notify("已停止视觉微调，回到手动。");});
setInterval(async()=>{
 render();if(!live()||![1,2].includes(status.state)||busy||heartbeatBusy||pending.size||performance.now()-lastBeat<500)return;
 heartbeatBusy=true;lastBeat=performance.now();try{await send(36,packet(4));}catch(e){log("视觉微调心跳："+e.message);}finally{heartbeatBusy=false;}
},250);
window.XgxPolarAlign={receive,reset};render();
})();
