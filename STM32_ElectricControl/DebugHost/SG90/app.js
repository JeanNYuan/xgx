"use strict";
const $=id=>document.getElementById(id);
let port=null,reader=null,writer=null,readTask=null,closing=false,sequence=0,buffer="",state=null,stateAt=0,intent=false;
let changeTimer=0,changeBusy=false,changeAgain=false,generation=0;
const pending=new Map();let writeChain=Promise.resolve();
function notify(message,bad=false){$("notice").textContent=message;$("notice").classList.toggle("bad",bad);}
function log(message){const lines=$("log").textContent.split("\n").slice(-99);lines.push(new Date().toLocaleTimeString()+"  "+message);$("log").textContent=lines.join("\n");$("log").scrollTop=$("log").scrollHeight;}
const fresh=()=>!!writer&&!!state&&performance.now()-stateAt<1000;
function value(id){const n=Number($(id).value);if(!$(id).value.trim()||!Number.isFinite(n))throw Error("请填写有效数值");return n;}
function config(){const frequency=value("frequency"),pulse=value("pulse");if(!Number.isInteger(frequency)||frequency<20||frequency>200)throw Error("频率范围20～200 Hz；SG90先用50 Hz");if(!Number.isInteger(pulse)||pulse<500||pulse>2500)throw Error("脉宽范围500～2500 μs");return {frequency,pulse};}
function bounds(){const min=value("minPulse"),max=value("maxPulse");if(!Number.isInteger(min)||!Number.isInteger(max)||min<500||max>2500||min>=max)throw Error("端点应满足500 ≤ 最小值 < 最大值 ≤ 2500");return {min,max};}
function syncPulse(pulse){
 $("pulse").value=Math.round(pulse);$("slider").value=String(pulse);
 try{const {min,max}=bounds();$("angle").value=((pulse-min)*180/(max-min)).toFixed(1);}catch{}
}
function render(){
 const live=fresh();$("connect").disabled=!!port;$("disconnect").disabled=!port;
 $("enable").disabled=!live||intent||!!state?.enabled;$("apply").disabled=!live||!intent;$("stop").disabled=!writer;
 $("connection").textContent=!port?"未连接":live?"已连接 · 115200":state?"设备反馈已中断":"等待 SG90_TEST 反馈";
 $("outputState").textContent=!live?"等待设备":state.enabled?"PWM 输出中":"已停止";$("outputState").classList.toggle("on",live&&!!state?.enabled);
 if(!live){for(const id of ["actualPulse","actualFrequency","actualPeriod","actualDuty","age","uptime","fault","errors","firmware"])$(id).textContent="—";$("wavePath").setAttribute("d","M20 100H580");$("waveLabel").textContent="等待设备回读";return;}
 $("actualPulse").textContent=state.pulse;$("actualFrequency").textContent=(1e6/state.period).toFixed(2);$("actualPeriod").textContent=(state.period/1000).toFixed(3);$("actualDuty").textContent=state.enabled?(state.pulse*100/state.period).toFixed(2):"0.00";
 $("age").textContent=Math.round(performance.now()-stateAt)+" ms";$("uptime").textContent=(state.time/1000).toFixed(1)+" s";$("firmware").textContent="SG90_TEST / PD15";$("errors").textContent=state.errors;
 $("fault").textContent=["正常","心跳超时，PWM已停止","KEY0停止","定时器错误"][state.fault]??("状态"+state.fault);
 const right=20+560*state.pulse/state.period;$("wavePath").setAttribute("d",state.enabled?`M20 100V40H${right}V100H580`:"M20 100H580");$("waveLabel").textContent=state.enabled?state.pulse+" μs 高电平 / "+(state.period/1000).toFixed(2)+" ms 周期":"输出已关闭 · PD15低电平";
}
function receive(line){
 const a=line.trim().split(",");if(a[0]!=="SG90")return;
 if(a[1]==="ACK"&&a.length===4){const seq=Number(a[2]),code=Number(a[3]),p=pending.get(seq);if(p){pending.delete(seq);clearTimeout(p.timer);if(code===0)p.resolve();else p.reject(Error(code===-2?"固件拒绝参数范围":code===-6?"KEY0按下，不能启用PWM":"固件拒绝命令："+code));}return;}
 if(a[1]==="STATE"&&a.length===9){const n=a.slice(2).map(Number);if(n.some(x=>!Number.isInteger(x)||x<0)||n[1]>1||n[2]<20||n[2]>200||n[3]<500||n[3]>2500||n[4]<5000||n[4]>50000)return;
  state={time:n[0],enabled:n[1],frequency:n[2],pulse:n[3],period:n[4],fault:n[5],errors:n[6]};stateAt=performance.now();if(state.fault){intent=false;generation++;clearTimeout(changeTimer);}render();
 }
}
function chunk(text){buffer+=text;if(buffer.length>4096)buffer=buffer.slice(-1024);let end;while((end=buffer.indexOf("\n"))>=0){const line=buffer.slice(0,end);buffer=buffer.slice(end+1);receive(line);}}
function send(command){
 if(!writer)return Promise.reject(Error("请先连接串口"));
 const seq=++sequence,packet=`SG90,${seq},${command}\n`,target=writer;
 return new Promise((resolve,reject)=>{
  const timer=setTimeout(()=>{pending.delete(seq);reject(Error("设备应答超时，请核对固件和PB6/PB7接线"));},800);pending.set(seq,{resolve,reject,timer});
  writeChain=writeChain.catch(()=>{}).then(()=>{if(target!==writer)throw Error("串口已断开");return target.write(new TextEncoder().encode(packet));});
  writeChain.catch(error=>{const p=pending.get(seq);if(p){pending.delete(seq);clearTimeout(p.timer);p.reject(error);}});
 });
}
async function readLoop(){
 const decoder=new TextDecoder();try{while(reader){const {value,done}=await reader.read();if(done)break;chunk(decoder.decode(value,{stream:true}));}}
 catch(error){if(!closing)log("串口接收："+error.message);}finally{if(!closing){notify("串口已中断，PWM将由固件超时关闭",true);void disconnect(false);}}
}
async function connect(){
 if(!navigator.serial){notify("请用桌面Edge或Chrome打开本页，支持Web Serial的浏览器才可连接",true);return;}
 try{port=await navigator.serial.requestPort();await port.open({baudRate:115200,dataBits:8,stopBits:1,parity:"none",flowControl:"none"});writer=port.writable.getWriter();reader=port.readable.getReader();closing=false;state=null;stateAt=0;buffer="";intent=false;generation++;readTask=readLoop();render();log("串口已打开，115200 8N1；读取状态，不启用输出");await send("GET");notify("已连接。确认PD15及供电后，点击“启用PWM”");}
 catch(error){notify(error.message,true);await disconnect(false);}
}
async function disconnect(stopOutput=true){
 if(closing)return;closing=true;intent=false;generation++;clearTimeout(changeTimer);
 if(stopOutput&&writer)try{await send("OFF");}catch(error){log("停止请求未确认："+error.message);}
 try{if(reader){await reader.cancel();await readTask;reader.releaseLock();}}catch{}
 reader=null;try{if(writer)writer.releaseLock();}catch{}writer=null;
 for(const p of pending.values()){clearTimeout(p.timer);p.reject(Error("串口已断开"));}pending.clear();
 try{if(port)await port.close();}catch{}port=null;state=null;buffer="";closing=false;render();
}
async function apply(enable=false){
 if(!fresh())throw Error("等待SG90_TEST设备反馈后再操作");
 const c=config(),token=generation;if(enable)intent=true;if(!intent)return;
 try{await send(`PWM,${c.frequency},${c.pulse},1`);if(token===generation)log(`已接受PWM：${c.frequency} Hz / ${c.pulse} μs`);}
 catch(error){if(token===generation){intent=false;generation++;try{await send("OFF");}catch{}}throw error;}finally{render();}
}
async function stop(){intent=false;generation++;clearTimeout(changeTimer);changeAgain=false;try{await send("OFF");notify("已停止PWM，PD15保持低电平");log("停止PWM");}catch(error){notify(error.message,true);}render();}
function schedule(){
 if(!$("live").checked||!intent||!fresh())return;
 clearTimeout(changeTimer);changeTimer=setTimeout(async()=>{
  if(changeBusy){changeAgain=true;return;}changeBusy=true;
  try{await apply();}catch(error){notify(error.message,true);}finally{changeBusy=false;if(changeAgain){changeAgain=false;schedule();}}
 },80);
}
$("connect").onclick=connect;$("disconnect").onclick=()=>disconnect();$("stop").onclick=stop;
$("enable").onclick=()=>apply(true).then(()=>notify("PWM已启用，可调脉宽；角度仅为估算目标")).catch(e=>notify(e.message,true));
$("apply").onclick=()=>apply().then(()=>notify("参数已发送，请核对右侧设备回读")).catch(e=>notify(e.message,true));
$("slider").oninput=()=>{syncPulse(Number($("slider").value));schedule();};$("pulse").onchange=()=>{try{const pulse=value("pulse");syncPulse(pulse);schedule();}catch(e){notify(e.message,true);}};
$("frequency").onchange=schedule;$("angle").onchange=()=>{try{const angle=value("angle");if(angle<0||angle>180)throw Error("角度范围0～180°");const {min,max}=bounds();syncPulse(min+angle*(max-min)/180);schedule();}catch(e){notify(e.message,true);}};
for(const b of document.querySelectorAll("[data-pulse]"))b.onclick=()=>{syncPulse(Number(b.dataset.pulse));schedule();};
for(const [id,delta]of [["minus",-10],["plus",10]])$(id).onclick=()=>{try{syncPulse(Math.max(500,Math.min(2500,value("pulse")+delta)));schedule();}catch(e){notify(e.message,true);}};
$("rangeApply").onclick=()=>{try{const {min,max}=bounds();$("slider").min=min;$("slider").max=max;$("minLabel").textContent=min+" μs";$("maxLabel").textContent=max+" μs";syncPulse(Math.max(min,Math.min(max,value("pulse"))));notify("端点已更新，仅用于本页角度换算；点击应用才下发新目标");}catch(e){notify(e.message,true);}};
$("clear").onclick=()=>$("log").textContent="";
setInterval(()=>{if(intent&&!fresh()){intent=false;generation++;clearTimeout(changeTimer);notify("设备反馈中断，已停止心跳，固件将停止PWM",true);}render();},200);
setInterval(()=>{if(intent&&fresh()&&!pending.size)void send("PING").catch(e=>{intent=false;generation++;notify(e.message,true);});},400);
window.addEventListener("beforeunload",()=>{intent=false;generation++;if(writer)void send("OFF").catch(()=>{});});render();
