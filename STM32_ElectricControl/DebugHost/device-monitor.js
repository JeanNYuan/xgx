(function(root,factory){
 const api=factory();if(typeof module==="object"&&module.exports)module.exports=api;else root.DeviceMonitor=api;
})(typeof globalThis!=="undefined"?globalThis:this,function(){
 "use strict";
 const devices=[
  ...["右后","右前","左前","左后","龙门架 A","龙门架 B"].map((name,i)=>({id:String(i),name:`${i+1}号 · ${name}`,link:"CAN1 · Emm",kind:"stepper",signals:[["speed","速度","RPM"],["position","位置","°"],["error","位置误差","°"]]})),
  {id:"dm",name:"DM4310 · 云台",link:"CAN2 · ID1",kind:"dm",signals:[["position","位置","rad"],["speed","速度","rad/s"],["torque","扭矩","N·m"],["commandPosition","规划位置","rad"],["commandSpeed","规划速度","rad/s"],["goalPosition","最终目标","rad"]]},
  ...[[7,"HX-06L转盘","UART5 · PC12 TX / PD2 RX"]].map(([id,name,link])=>({id:"servo"+id,name:`${id}号 · ${name}`,link,kind:"servo",signals:[["position","角度","°"],["voltage","电压","V"],["temperature","温度","℃"]]}))
  ,{id:"gripper",name:"SG90 · 夹爪",link:"PD15 · TIM4_CH4 · 无物理反馈",kind:"pwm",signals:[["pulse","PWM指令","μs"],["target","目标脉宽","μs"]]}
 ];
 const dmStates={0:"失能",1:"使能",8:"过压",9:"欠压",10:"过流",11:"MOS过温",12:"电机过温",13:"通信丢失",14:"过载"};
 class Store{
  constructor(){this.clear();}
  clear(){this.motion=null;this.latest=new Map();this.history=new Map(devices.map(d=>[d.id,[]]));}
  field(s,bit,age,elapsed=0){return !!(s.valid&(1<<bit))&&Number.isFinite(age)&&age+elapsed<1500;}
  view(id,now,connected=true){
   const item=this.latest.get(id),spec=devices.find(d=>d.id===id);
   if(!item)return {online:false,tone:"off",status:"等待反馈",age:null,values:{}};
   const s=item.raw,elapsed=Math.max(0,now-item.received),packetLive=connected&&elapsed<1200;
   const age=Number.isFinite(s.age)?s.age+elapsed:null;
   let online=packetLive&&s.online,values={},status="离线",tone="off";
   if(spec.kind==="pwm"){
    online=packetLive&&s.initialized;
    if(online){values={pulse:s.enabled?s.pulse:null,target:s.target};status=s.latched?"失能锁存":s.fault?"PWM故障":s.enabled?(s.moving?"PWM渐变中 · 无角度反馈":"PWM保持 · 无角度反馈"):"脉冲关闭 · 无角度反馈";tone=s.latched||s.fault?"bad":s.enabled?"good":"warn";}
   }else if(spec.kind==="servo"){
    online=online&&this.field(s,0,s.age,elapsed);
    if(packetLive){
     if(online)values.position=s.position*0.24;
     if(this.field(s,1,s.voltageAge,elapsed))values.voltage=s.voltage/1000;
     if(this.field(s,2,s.tempAge,elapsed))values.temperature=s.temperature;
    }
    if(online){
     const voltageOk=Number.isFinite(values.voltage)&&values.voltage>=6&&values.voltage<=8.4;
     const load=this.field(s,3,s.loadAge,elapsed)?(s.loaded?"使能":"卸力"):"力矩待回读";
     const mode=this.field(s,4,s.modeAge,elapsed)?(s.mode?"电机模式":"位置模式"):"模式待回读";
     status=[!Number.isFinite(values.voltage)?"电压待回读":!voltageOk?"电压告警":"",load,mode].filter(Boolean).join(" · ");
     tone=!voltageOk?"bad":s.loaded&&s.mode===0?"good":"warn";
    }
   }else if(online){
    for(const [key] of spec.signals)if(Number.isFinite(s[key]))values[key]=s[key];
    if(spec.kind==="dm"){
     if(this.motion&&now-this.motion.received<1200){values.commandPosition=this.motion.packet.position;values.commandSpeed=this.motion.packet.velocity;values.goalPosition=this.motion.packet.goal;}
     status=dmStates[s.state]??`状态 ${s.state}`;tone=s.state===1?"good":s.state===0?"warn":"bad";}
    else{status=(s.flags&12)?"堵转":(s.flags&1)?"使能":"失能";tone=(s.flags&12)?"bad":(s.flags&1)?"good":"warn";}
   }
   return {online:!!online,status,tone,age,values};
  }
  put(id,raw,time,received){
   this.latest.set(id,{raw,time,received});
   const sample=this.view(id,received),rows=this.history.get(id);
   rows.push({at:received,time,online:sample.online,age:raw.age,values:{...sample.values},state:raw.flags??raw.state??raw.mode??"",result:raw.result??"",done:raw.done??""});
   while(rows.length&&(rows.length>6000||received-rows[0].at>600000))rows.shift();
  }
  telemetry(packet,received){
   packet.motors.forEach((m,i)=>this.put(String(i),m,packet.time,received));
   this.put("dm",packet.dm,packet.time,received);
  }
  dmMotion(packet,received){this.motion={packet,received};}
  servos(packet,received){packet.items.forEach(s=>{if(s.id===7)this.put("servo"+s.id,s,packet.time,received);});}
  gripper(packet,received){this.put("gripper",packet,packet.time,received);}
  series(id,key,now,span=30000){
   return this.history.get(id).filter(p=>p.at>=now-span&&p.at<=now).map(p=>({time:p.at,value:p.online?(p.values[key]??null):null}));
  }
  csv(){
   const lines=["device,device_time_ms,host_time_ms,online,feedback_age_ms,signal,value,unit,flags_or_state,command_result,done_count,data_source"];
   for(const spec of devices)for(const p of this.history.get(spec.id))for(const [key,,unit]of spec.signals)
    lines.push([spec.kind==="pwm"?"SG90_PWM_command":spec.id.startsWith("servo")?spec.id:spec.id==="dm"?"DM4310":Number(spec.id)+1,p.time,p.at.toFixed(1),p.online?1:0,p.age,key,p.online?(p.values[key]??""):"",unit,p.state,p.result,p.done,spec.kind==="pwm"?"local_pwm_command":spec.kind==="dm"&&["commandPosition","commandSpeed","goalPosition"].includes(key)?"trajectory_reference":"device_feedback"].join(","));
   return lines.length>1?lines.join("\r\n"):null;
  }
 }
 return {devices,Store};
});
