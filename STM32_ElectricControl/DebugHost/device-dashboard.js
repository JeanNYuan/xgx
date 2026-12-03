"use strict";
const deviceStore=new DeviceMonitor.Store();
const deviceCards=new Map();
// Canvas uses reception time. Missing/stale samples break the trace rather than
// joining two separated runs or carrying a previous position forward forever.
function paintFeedback(canvas,data,end,compact=false){
 const ctx=canvas.getContext("2d"),width=canvas.clientWidth,height=canvas.clientHeight,dpr=window.devicePixelRatio||1;
 if(width<=0||height<=0)return;
 canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);
 const left=compact?45:56,right=12,top=12,bottom=22,w=width-left-right,h=height-top-bottom;
 const valid=data.filter(p=>Number.isFinite(p.value));
 let lo=valid.length?Math.min(...valid.map(p=>p.value)):0,hi=valid.length?Math.max(...valid.map(p=>p.value)):1;
 const pad=Math.max((hi-lo)*0.15,0.1);lo-=pad;hi+=pad;
 ctx.font='11px "Segoe UI"';ctx.lineWidth=1;ctx.textAlign="start";
 for(let i=0;i<=2;i++){
  const y=top+h*i/2;ctx.strokeStyle="#263346";ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(width-right,y);ctx.stroke();
  ctx.fillStyle="#869ab3";ctx.fillText((hi-(hi-lo)*i/2).toFixed(1),2,y+4);
 }
 ctx.strokeStyle="#56dac4";ctx.lineWidth=2;ctx.beginPath();let previous=null;
 for(const p of data){
  if(!Number.isFinite(p.value)){previous=null;continue;}
  const x=left+w*(1-(end-p.time)/30000),y=top+h*(hi-p.value)/(hi-lo);
  if(previous&&p.time-previous.time<=1200)ctx.lineTo(x,y);else ctx.moveTo(x,y);previous=p;
 }
 ctx.stroke();
 if(!valid.length){ctx.fillStyle="#869ab3";ctx.textAlign="center";ctx.fillText("暂无有效反馈",width/2,height/2);ctx.textAlign="start";}
 ctx.fillStyle="#869ab3";ctx.fillText("−30 s",left,height-3);ctx.fillText("现在",width-36,height-3);
}
function makeDeviceCards(){
 const container=document.getElementById("deviceCards");
 for(const spec of DeviceMonitor.devices){
  const card=document.createElement("article");card.className="device-card";
  const heading=document.createElement("div");heading.className="device-card-head";
  const name=document.createElement("strong");name.textContent=spec.name;
  const badge=document.createElement("span");badge.className="status-badge off";badge.textContent="等待反馈";
  heading.appendChild(name);heading.appendChild(badge);card.appendChild(heading);
  const link=document.createElement("div");link.className="device-card-link";link.textContent=spec.link;card.appendChild(link);
  const status=document.createElement("div");status.className="device-card-status off";card.appendChild(status);
  const readout=document.createElement("div");readout.className="device-card-readout";
  const value=document.createElement("strong"),unit=document.createElement("span"),select=document.createElement("select");select.setAttribute("aria-label",spec.name+"曲线信号");
  for(const [key,label] of spec.signals){const option=document.createElement("option");option.value=key;option.textContent=label;select.appendChild(option);}
  readout.appendChild(value);readout.appendChild(unit);readout.appendChild(select);card.appendChild(readout);
  const graph=document.createElement("canvas");graph.setAttribute("aria-label",spec.name+"独立反馈曲线");card.appendChild(graph);
  const detail=document.createElement("button");detail.textContent="查看详细曲线 →";detail.className="device-detail";
  detail.onclick=()=>{document.getElementById("plotMotor").value=spec.id;configurePlotSignal(select.value);document.getElementById("chart").scrollIntoView({behavior:"smooth",block:"center"});};
  card.appendChild(detail);container.appendChild(card);deviceCards.set(spec.id,{badge,status,value,unit,select,graph});
  select.onchange=()=>renderDeviceCards();
 }
}
function renderDeviceCards(){
 const now=performance.now();let online=0;
 for(const spec of DeviceMonitor.devices){
  const card=deviceCards.get(spec.id),view=deviceStore.view(spec.id,now,!!writer),signal=card.select.value;
  if(view.online&&spec.kind!=="pwm")online++;
  card.badge.textContent=spec.kind==="pwm"?(view.online?"控制器就绪":"无控制状态"):(view.online?"在线":"离线");card.badge.className="status-badge "+(view.online?"good":"off");
  card.status.textContent=view.status+(view.age===null?"":" · 最近反馈 "+Math.round(view.age)+" ms");card.status.className="device-card-status "+view.tone;
  card.value.textContent=Number.isFinite(view.values[signal])?view.values[signal].toFixed(2):"—";
  card.unit.textContent=spec.signals.find(s=>s[0]===signal)[2];
  paintFeedback(card.graph,deviceStore.series(spec.id,signal,now),now,true);
 }
 document.getElementById("deviceCount").textContent=online+" / 8 反馈在线 · SG90看PWM状态";
}
makeDeviceCards();
