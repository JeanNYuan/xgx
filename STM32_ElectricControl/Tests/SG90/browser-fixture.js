window.addEventListener('error',e=>document.body.dataset.testError=e.message);
(async()=>{
 const sleep=ms=>new Promise(r=>setTimeout(r,ms));
 const check=(ok,message)=>{if(!ok)throw Error(message);};
 const until=async fn=>{const end=performance.now()+2000;while(!fn()){if(performance.now()>end)throw Error('Timed out');await sleep(15);}};
 const writes=[];let enabled=0,frequency=50,pulse=1500;
 function feed(){receive(`SG90,STATE,12300,${enabled},${frequency},${pulse},${Math.round(1e6/frequency)},0,0`);}
 writer={releaseLock(){},async write(bytes){const line=new TextDecoder().decode(bytes).trim();writes.push(line);const a=line.split(',');if(a[2]==='PWM'){frequency=Number(a[3]);pulse=Number(a[4]);enabled=Number(a[5]);}else if(a[2]==='OFF')enabled=0;queueMicrotask(()=>{receive(`SG90,ACK,${a[1]},0`);feed();});}};
 port={async close(){}};feed();
 check(!writes.length&&!enabled,'Connecting/reading state enabled output');
 check(document.getElementById('apply').disabled,'Apply should require explicit enable');
 document.getElementById('frequency').value=60;document.getElementById('pulse').value=1600;
 document.getElementById('enable').click();await until(()=>enabled===1&&pending.size===0);check(writes.some(s=>s.endsWith('PWM,60,1600,1')),'Enable packet mismatch');
 document.getElementById('minus').click();await sleep(150);check(pulse===1590,'10us jog/live update failed');
 document.getElementById('live').checked=false;document.getElementById('plus').click();await sleep(150);check(pulse===1590,'Unchecked live update still moved');
 document.getElementById('apply').click();await until(()=>pulse===1600);check(document.getElementById('actualPulse').textContent==='1600','Readback missing');
 await sleep(450);check(writes.some(s=>s.endsWith(',PING')),'Heartbeat missing');
 document.getElementById('live').checked=true;document.getElementById('slider').value=1750;document.getElementById('slider').dispatchEvent(new Event('input'));
 document.getElementById('stop').click();await until(()=>!enabled);const offIndex=writes.findLastIndex(s=>s.endsWith(',OFF'));await sleep(150);check(!writes.slice(offIndex+1).some(s=>s.includes(',PWM,')),'A delayed live update re-enabled after stop');
 const count=writes.length;document.getElementById('minPulse').value=500;document.getElementById('maxPulse').value=2500;document.getElementById('rangeApply').click();await sleep(100);check(writes.length===count,'Changing calibration emitted PWM');check(document.getElementById('slider').min==='500','Endpoint calibration failed');
 stateAt=performance.now()-2000;render();check(document.getElementById('enable').disabled&&document.getElementById('actualPulse').textContent==='—','Stale telemetry stayed live');
 feed();check(config().frequency===60,'Frequency config mismatch');
 await disconnect();check(!writer&&!port&&!intent,'Disconnect cleanup failed');
 notify('模拟验证通过：默认关闭、显式启用、微调、回读、心跳、停止取消延迟更新和断连。未连接硬件。');
 document.body.dataset.browserChecks='passed';document.body.dataset.layoutWidth=document.documentElement.scrollWidth+'/'+innerWidth;
})().catch(error=>{document.body.dataset.testError=error.stack||error.message;document.body.appendChild(document.createTextNode(error.stack));});
