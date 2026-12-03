(function(root){
"use strict";
const gantry={5:{pulses:8000,rpm:350,acc:250,mode:18},6:{pulses:800,rpm:350,acc:250,mode:18}};
const defaults={driveSpeed:250,turnSpeed:1.5,rampAcceleration:600,gantry,gimbal:{position:-2,speed:10},servo7:{angle:140,time:10},gripper:{pulse:1600,time:20}};
defaults.axisDrafts=()=>({5:{...gantry[5]},6:{...gantry[6]}});
defaults.step=(type)=>({type,device:[1,7].includes(type)?5:type===3?7:0,target:type===6?180:type===2?-2:type===3?140:type===5?1600:null,speed:[2,6].includes(type)?10:350,acc:250,duration:type===3?10:type===5?20:500,timeout:15000,timedGrip:false});
root.DebugDefaults=defaults;if(typeof module!=="undefined")module.exports=defaults;
})(globalThis);
