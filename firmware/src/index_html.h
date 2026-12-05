#pragma once
const char WEB_HTML[] PROGMEM = R"ROBOT_HTML(
<!doctype html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-S3 Robot LAN Test</title>
<style>
:root{color-scheme:dark}*{box-sizing:border-box}body{font:15px/1.5 system-ui;margin:0;background:#0b1221;color:#edf3ff}main{max-width:970px;margin:24px auto;padding:0 16px}h1{font-size:25px;margin:0}h2{font-size:17px;margin:0 0 12px}.muted{color:#a1b0c9}.grid{display:grid;grid-template-columns:1fr 1fr;gap:15px;margin-top:15px}.card{background:#182235;border:1px solid #34415b;border-radius:12px;padding:18px}.full{grid-column:1/-1}button{cursor:pointer;border:1px solid #52739e;border-radius:8px;padding:12px;background:#2a4260;color:#fff;font-weight:600;min-height:45px}button:hover{background:#375779}button:disabled{opacity:.45}.big{min-height:62px;font-size:18px}.danger{background:#a32842;border-color:#da556b}.armed{background:#18644f;border-color:#32a77f}.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:370px;margin:12px auto}.up{grid-column:2}.left{grid-column:1;grid-row:2}.stop{grid-column:2;grid-row:2}.right{grid-column:3;grid-row:2}.down{grid-column:2;grid-row:3}.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin:9px 0}label{min-width:135px}input{max-width:110px;background:#0d1728;color:white;border:1px solid #57708c;padding:9px;border-radius:7px}input[type=number]{width:110px}.stats{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}.stat{border:1px solid #34415b;padding:10px;border-radius:8px}.stat span{display:block;color:#aab6cc;font-size:12px}.stat strong{font-size:19px}#log{white-space:pre-wrap;background:#0c1626;border:1px solid #34415b;padding:12px;max-height:140px;overflow:auto}.warn{color:#ffb18a}small{color:#9daec8}@media(max-width:700px){.grid{grid-template-columns:1fr}.full{grid-column:auto}}
</style></head><body><main>
<h1>ESP32-S3 | Robot LAN Test</h1><p class="muted">MKE-M18, 2 encoder, MPU6050. Web chay truc tiep tren ESP32-S3, khong can FastAPI.</p>
<div class="row"><strong id="net">Connecting...</strong><span id="status">DISARMED</span><span class="warn">Dat banh xe tren gia do khi thu lan dau.</span></div>
<div class="grid">
<section class="card"><h2>1. Dieu khien 2 banh</h2>
<div class="row"><button class="armed" id="arm">ARM / Cho phep motor</button><button class="danger" onclick="cmd('DISARM')">DISARM</button></div>
<div class="row"><label>Xung thoi gian (ms)</label><input id="ms" type="number" min="100" max="600" step="50" value="300"><label>PWM (50-120)</label><input id="pwm" type="number" min="50" max="120" step="5" value="80"></div>
<div class="pad"><button class="big up" onclick="pulse('FWD')">TIEN</button><button class="big left" onclick="pulse('LEFT')">TRAI</button><button class="big danger stop" onclick="cmd('STOP')">DUNG</button><button class="big right" onclick="pulse('RIGHT')">PHAI</button><button class="big down" onclick="pulse('BACK')">LUI</button></div><small>Moi lan bam chay 100-600 ms; khong phai nhan-giu.</small></section>
<section class="card"><h2>2. Test tung cong MKE-M18</h2>
<p class="muted">Diem quan trong: kiem tra B co quay doc lap hay khong.</p>
<div class="row"><button onclick="pulse('A_FWD')">A CW</button><button onclick="pulse('A_BACK')">A CCW</button><button onclick="pulse('B_FWD')">B CW</button><button onclick="pulse('B_BACK')">B CCW</button></div>
<div class="row"><button onclick="cmd('FLIP_A')">Dao chieu A</button><button onclick="cmd('FLIP_B')">Dao chieu B</button></div>
<small>Cong A du kien la banh trai, B la banh phai. Neu B khong quay o ca 2 chieu, chua du co so de ket luan la loi code hay driver.</small></section>
<section class="card"><h2>3. Cam bien</h2><div class="stats">
<div class="stat"><span>Encoder trai</span><strong id="el">-</strong></div><div class="stat"><span>Encoder phai</span><strong id="er">-</strong></div>
<div class="stat"><span>Yaw (do)</span><strong id="yaw">-</strong></div><div class="stat"><span>Vin (V)</span><strong id="vin">-</strong></div>
<div class="stat"><span>X (m)</span><strong id="x">-</strong></div><div class="stat"><span>Y (m)</span><strong id="y">-</strong></div></div>
<p id="sensors" class="muted">Reading sensors...</p><p id="imu" class="muted">-</p></section>
<section class="card"><h2>4. Hi eu chuan / di theo kich thuoc</h2>
<div class="row"><label>CPR banh trai / phai (xung/vong)</label><span id="cpr">-</span></div>
<div class="row"><label>Duong kinh banh (mm)</label><input type="number" id="wheel" min="20" value="65"><button onclick="sendInput('WHEEL','wheel')">Luu</button></div>
<div class="row"><label>Khoang cach 2 banh (mm)</label><input type="number" id="track" min="50" value="180"><button onclick="sendInput('TRACK','track')">Luu</button></div>
<div class="row"><button onclick="cmd('ZERO')">Reset encoder/pose</button><button onclick="cmd('CALIMU')">Calibrate MPU</button></div>
<div class="row"><button onclick="cmd('FLIP_EL')">Dao encoder trai</button><button onclick="cmd('FLIP_ER')">Dao encoder phai</button><button onclick="cmd('FLIP_YAW')">Dao chieu yaw</button></div>
<div class="row"><label>Di thang (cm)</label><input type="number" id="cm" value="10" min="-100" max="100"><button onclick="sendInput('DRIVE','cm')">DRIVE</button></div>
<div class="row"><label>Quay (do)</label><input type="number" id="degrees" value="30" min="-180" max="180"><button onclick="sendInput('TURN','degrees')">TURN</button></div>
<small>CPR tung banh duoc co dinh trong firmware. DRIVE/TURN can cam bien hoat dong.</small></section>
<section class="card full"><h2>Nhat ky va chan doan</h2><div id="log">Waiting...</div><small>Chi su dung tren Wi-Fi noi bo dang tin cay. Khong mo port 80 len Internet.</small></section>
</div></main>
<script>
const E=id=>document.getElementById(id);let busy=false,lastMode='IDLE',prevEvent='',lastArmed=false;
function log(s){E('log').textContent=new Date().toLocaleTimeString()+'  '+s+'\n'+E('log').textContent.slice(0,1700)}
async function api(action,value){const body=new URLSearchParams({action});if(value!==undefined)body.set('value',String(value));if(['FWD','BACK','LEFT','RIGHT','A_FWD','A_BACK','B_FWD','B_BACK'].includes(action))body.set('pwm',String(Number(E('pwm').value)));if(action==='ARM')body.set('confirm','YES');const r=await fetch('/api/command',{method:'POST',headers:{'X-Robot-Control':'1'},body});const data=await r.json();if(!r.ok)throw Error(data.message||'HTTP '+r.status);return data}
async function cmd(action,value){if(busy && action!=='STOP' && action!=='DISARM')return;busy=true;try{const r=await api(action,value);log(r.message)}catch(e){log('ERROR '+action+': '+e.message)}finally{busy=false}}
function pulse(action){cmd(action,Number(E('ms').value))}function sendInput(action,id){cmd(action,Number(E(id).value))}
E('arm').onclick=()=>{if(confirm('Da nang banh khoi san va san sang test motor?'))cmd('ARM')};
function num(x,d=2){return Number.isFinite(x)?x.toFixed(d):'-'}
async function refresh(){try{const r=await fetch('/api/status',{cache:'no-store'});if(!r.ok)throw Error('HTTP '+r.status);const s=await r.json();
E('net').textContent='IP '+s.wifi_ip+' | RSSI '+s.rssi+' dBm';E('status').textContent=(s.armed?'ARMED':'DISARMED')+' | '+s.mode;
E('el').textContent=s.enc_left;E('er').textContent=s.enc_right;E('yaw').textContent=num(s.yaw_deg,1);E('vin').textContent=s.voltage_v==null?'-':num(s.voltage_v,2);E('x').textContent=num(s.x_m,3);E('y').textContent=num(s.y_m,3);
E('sensors').textContent='MKE '+(s.mke_ok?'OK':'FAIL')+' | MPU '+(s.mpu_ok?'OK':'FAIL')+' | Gyro Z '+num(s.gyro_z,2)+' deg/s';
E('imu').textContent='Accel ('+num(s.accel_x)+', '+num(s.accel_y)+', '+num(s.accel_z)+') g | Temp '+num(s.imu_temp,1)+' C';
E('cpr').textContent=num(s.cpr_left,2)+' / '+num(s.cpr_right,2);
if(document.activeElement!==E('wheel'))E('wheel').value=Math.round(s.wheel_mm);
if(document.activeElement!==E('track'))E('track').value=Math.round(s.track_mm);
lastMode=s.mode;lastArmed=s.armed;
if(s.event!==prevEvent){prevEvent=s.event;log(s.event)}
}catch(e){E('net').textContent='LOST CONNECTION';lastMode='IDLE'}}
setInterval(refresh,500);refresh();
setInterval(async()=>{if(!lastArmed || !['DRIVE','TURN'].includes(lastMode))return;try{await fetch('/api/heartbeat',{method:'POST',headers:{'X-Robot-Control':'1'}})}catch(e){}},400);
document.addEventListener('visibilitychange',()=>{if(document.hidden)cmd('STOP')});
window.addEventListener('keydown',e=>{if(e.target instanceof HTMLInputElement)return;if(e.code==='Space'){e.preventDefault();if(!e.repeat)cmd('STOP')}});
</script></body></html>
)ROBOT_HTML";
