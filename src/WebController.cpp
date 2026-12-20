#include "WebController.h"
#include <ESPmDNS.h>

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 Robot Dog - LU9685</title>
<style>
  *{box-sizing:border-box}
  body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#f1f5f9;margin:0;padding:10px;max-width:1100px;margin-inline:auto}
  .top{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:8px;margin-bottom:8px}
  h1{font-size:1.1rem;margin:0;color:#38bdf8}
  .top-act{display:flex;gap:6px}
  .top-act button{padding:7px 12px;font-size:.8rem}
  .badge{display:block;padding:6px 10px;border-radius:8px;font-size:.78rem;background:#1e293b;border:1px solid #334155;margin-bottom:6px}
  .hint{font-size:.78rem;color:#94a3b8;margin-bottom:10px;min-height:1.1em}
  .tabs{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-bottom:12px;background:#1e293b;padding:4px;border-radius:10px}
  .tab{padding:9px 4px;border:0;border-radius:7px;font-weight:700;font-size:.78rem;background:transparent;color:#94a3b8;cursor:pointer}
  .tab.active{background:#2563eb;color:#fff}
  .pane{display:none}
  .pane.active{display:block}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(100px,1fr));gap:8px;margin-bottom:10px}
  .dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:420px;margin:0 auto 12px}
  .dpad button{padding:14px 6px;font-size:.86rem}
  button{padding:10px 8px;border:0;border-radius:8px;font-weight:600;background:#2563eb;color:#fff;cursor:pointer;font-size:.82rem}
  button.sec{background:#334155}
  button.warn{background:#dc2626}
  button.stop{background:#ea580c}
  button.ok{background:#059669}
  .legs{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:10px}
  .card{background:#1e293b;border:1px solid #334155;border-radius:10px;padding:12px;margin-bottom:10px}
  .card h3{margin:0 0 10px;font-size:.95rem;color:#93c5fd}
  .row{margin-bottom:8px;padding-bottom:6px;border-bottom:1px solid #334155}
  .row:last-child{border-bottom:0;margin-bottom:0}
  .lbl{display:flex;justify-content:space-between;font-size:.84rem;margin-bottom:3px}
  input[type=range]{width:100%;accent-color:#3b82f6}
  .cal{display:flex;flex-wrap:wrap;gap:5px;align-items:center;margin-top:5px;font-size:.8rem}
  .cal button{padding:4px 8px;font-size:.75rem}
  .cal input[type=number]{width:54px;padding:3px 4px;border-radius:6px;border:1px solid #475569;background:#0f172a;color:#f1f5f9;text-align:center}
  .init-badge{color:#34d399;font-weight:700}
  .stat-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:8px;margin-bottom:8px}
  .stat-box{background:#0f172a;border:1px solid #334155;border-radius:8px;padding:8px}
  .stat-k{font-size:.72rem;color:#94a3b8}
  .stat-v{font-size:1rem;font-weight:700;color:#f8fafc;margin-top:2px}
  .meter{height:10px;background:#0f172a;border:1px solid #334155;border-radius:99px;overflow:hidden;margin-top:5px}
  .fill{height:100%;width:0%;background:#22c55e;transition:width .2s}
  .cam-wrap{display:flex;flex-direction:column;align-items:center;gap:8px}
  .cam-wrap img{width:100%;max-width:420px;min-height:180px;background:#090f1d;border:2px solid #38bdf8;border-radius:10px;object-fit:contain}
  .inp{padding:7px 9px;border-radius:7px;border:1px solid #475569;background:#0f172a;color:#f1f5f9;font-size:.82rem;width:100%}
  .money-res{padding:12px;border-radius:10px;background:#0f172a;border:2px solid #22c55e;text-align:center;font-size:1.15rem;font-weight:800;color:#34d399;margin-top:8px}
</style>
</head>
<body>
  <div class="top">
    <h1>Robot Dog (ESP32 + LU9685)</h1>
    <div class="top-act">
      <button class="stop" onclick="cmd('stop')">STOP GAIT</button>
      <button class="warn" onclick="cmd('off')">OFF PWM</button>
    </div>
  </div>
  <div id="status" class="badge">Connecting...</div>
  <div id="msg" class="hint">Sẵn sàng điều khiển. Chọn tab bên dưới để lái, chỉnh dáng đi hoặc hiệu chuẩn 12 servo.</div>

  <div class="tabs">
    <button id="tab0" class="tab active" onclick="showTab(0)">Điều khiển</button>
    <button id="tab1" class="tab" onclick="showTab(1)">Dáng đi &amp; IK</button>
    <button id="tab2" class="tab" onclick="showTab(2)">Hiệu chuẩn Servo</button>
    <button id="tab3" class="tab" onclick="showTab(3)">Cảm biến &amp; Tiền</button>
  </div>

  <!-- TAB 0: DIEU KHIEN -->
  <div id="pane0" class="pane active">
    <div class="card">
      <h3>Di chuyển (D-Pad)</h3>
      <div class="dpad">
        <button class="sec" onclick="cmd('sleft')">↖ NGANG TRÁI</button>
        <button onclick="cmd('walk')">▲ WALK</button>
        <button class="sec" onclick="cmd('sright')">NGANG PHẢI ↗</button>
        <button onclick="cmd('left')">◄ LEFT</button>
        <button class="stop" onclick="cmd('stop')">■ STOP</button>
        <button onclick="cmd('right')">RIGHT ►</button>
        <button class="sec" onclick="cmd('crawl')">CRAWL (3 CHÂN)</button>
        <button onclick="cmd('back')">▼ BACK</button>
        <button id="btnBal" class="sec" onclick="cmd('balance','Da chuyen trang thai tu can bang!')">BALANCE: OFF</button>
      </div>
    </div>

    <div class="card">
      <h3>Tư thế nhanh</h3>
      <div class="grid">
        <button class="ok" onclick="cmd('stand')">STAND (Đứng)</button>
        <button id="btnSit" class="sec" onclick="cmd('sit')">SIT</button>
        <button id="btnLie" class="sec" onclick="cmd('lie')">LIE</button>
        <button id="btnWave" class="sec" onclick="cmd('wave')">WAVE</button>
        <button class="sec" onclick="cmd('home')">HOME 90°</button>
      </div>
    </div>

    <div class="card">
      <h3>Cân chỉnh nhanh hướng thẳng &amp; IMU</h3>
      <div class="grid">
        <button class="sec" onclick="cmd('steer_l','Da bu huong sang TRAI (-2%) & luu Flash')">← BÙ TRÁI</button>
        <button id="btnSteer" class="sec" onclick="cmd('steer_0','Da dat bu thang = 0% & luu Flash')">THẲNG: 0%</button>
        <button class="sec" onclick="cmd('steer_r','Da bu huong sang PHAI (+2%) & luu Flash')">BÙ PHẢI →</button>
        <button class="sec" onclick="cmd('imucal','Da hieu chuan 0 do cho MPU6050!')">CAL IMU (0°)</button>
        <button id="btnAuto" class="sec" onclick="cmd('auto','Da chuyen che do AUTO tranh vat can!')">AUTO: OFF</button>
      </div>
    </div>
  </div>

  <!-- TAB 1: DANG DI & TEST IK -->
  <div id="pane1" class="pane">
    <div class="legs">
      <div class="card">
        <h3>Chỉnh Dáng Đi (Gait — Chỉnh nóng khi đang đi)</h3>
        <div class="row">
          <div class="lbl"><span>Chiều cao thân (h)</span><b id="ghv">180 mm</b></div>
          <input id="gh" type="range" min="120" max="210" value="180" oninput="onGait()">
        </div>
        <div class="row">
          <div class="lbl"><span>Bước sải (stride)</span><b id="gstv">44 mm</b></div>
          <input id="gst" type="range" min="10" max="100" value="44" oninput="onGait()">
        </div>
        <div class="row">
          <div class="lbl"><span>Độ nhấc chân (lift)</span><b id="gliv">26 mm</b></div>
          <input id="gli" type="range" min="5" max="55" value="26" oninput="onGait()">
        </div>
        <div class="row">
          <div class="lbl"><span>Chu kỳ bước (nhỏ = nhanh)</span><b id="gmsv">500 ms</b></div>
          <input id="gms" type="range" min="350" max="2000" step="10" value="500" oninput="onGait()">
        </div>
        <div class="grid" style="margin-top:10px;margin-bottom:0">
          <button onclick="cmd('walk')">Chạy thử WALK</button>
          <button class="ok" onclick="cmd('save','Da luu thong so Gait vao Flash!')">SAVE FLASH</button>
        </div>
      </div>

      <div class="card">
        <h3>Test Từng Chân (IK mm — Kê giá đỡ)</h3>
        <div class="cal" style="margin-bottom:8px">
          <button id="ikL0" class="ok" onclick="selLeg(0)">FL</button>
          <button id="ikL1" class="sec" onclick="selLeg(1)">FR</button>
          <button id="ikL2" class="sec" onclick="selLeg(2)">RL</button>
          <button id="ikL3" class="sec" onclick="selLeg(3)">RR</button>
          <button class="sec" onclick="quickIk(0,0,180)">Gốc</button>
          <button class="sec" onclick="quickIk(0,0,145)">Nhấc</button>
          <button class="sec" onclick="quickIk(35,0,180)">Trước</button>
          <button class="sec" onclick="quickIk(-35,0,180)">Sau</button>
          <button class="sec" onclick="quickIk(0,25,180)">Ngoài</button>
        </div>
        <div class="row">
          <div class="lbl"><span>X (Tiến / Lùi)</span><b id="ikxv">0 mm</b></div>
          <input id="ikx" type="range" min="-60" max="60" value="0" oninput="onIk()">
        </div>
        <div class="row">
          <div class="lbl"><span>Y (Ngoài / Trong)</span><b id="ikyv">0 mm</b></div>
          <input id="iky" type="range" min="-40" max="40" value="0" oninput="onIk()">
        </div>
        <div class="row">
          <div class="lbl"><span>Z (Cao / Thấp)</span><b id="ikzv">180 mm</b></div>
          <input id="ikz" type="range" min="120" max="215" value="180" oninput="onIk()">
        </div>
      </div>
    </div>
  </div>

  <!-- TAB 2: HIEU CHUAN 12 SERVO -->
  <div id="pane2" class="pane">
    <div class="card">
      <h3>Lưu tư thế &amp; Chiều cao đứng (Flash)</h3>
      <div class="cal" style="margin-bottom:10px">
        <span>Chiều cao đứng đo được (mm):</span>
        <input id="calH" type="number" min="80" max="215" value="180" style="width:68px">
        <button class="ok" onclick="saveCalHeight()">LƯU CHIỀU CAO (FLASH)</button>
      </div>
      <div class="grid" style="margin-bottom:0">
        <button class="sec" onclick="cmd('capture','Da lay goc hien tai lam goc ban dau (chua luu Flash)')">LẤY GÓC ĐỨNG</button>
        <button class="ok" onclick="cmd('capsit','Da luu tu the NGOI vao Flash!')">LƯU NGỒI</button>
        <button class="ok" onclick="cmd('caplie','Da luu tu the NAM vao Flash!')">LƯU NẰM</button>
        <button class="ok" onclick="cmd('capwave','Da luu tu the WAVE vao Flash!')">LƯU WAVE</button>
        <button class="ok" onclick="cmd('save','Da luu toan bo vao Flash!')">SAVE FLASH</button>
        <button class="warn" onclick="if(confirm('Khoi phuc goc mac dinh?'))cmd('resetcal','Da khoi phuc mac dinh')">RESET</button>
      </div>
    </div>
    <div class="legs" id="legs"></div>
  </div>

  <!-- TAB 3: CAM BIEN, GPS, MIC, ESP32-CAM & NHAN DIEN TIEN -->
  <div id="pane3" class="pane">
    <div class="legs">
      <div class="card">
        <h3>Cảm biến Khoảng cách &amp; An toàn</h3>
        <div class="stat-grid">
          <div class="stat-box">
            <div class="stat-k">Siêu âm Trái (32/35)</div>
            <div id="ussLVal" class="stat-v">-- cm</div>
            <div class="meter"><div id="ussLBar" class="fill"></div></div>
          </div>
          <div class="stat-box">
            <div class="stat-k">Siêu âm Phải (33/34)</div>
            <div id="ussRVal" class="stat-v">-- cm</div>
            <div class="meter"><div id="ussRBar" class="fill"></div></div>
          </div>
          <div class="stat-box">
            <div class="stat-k">IMU MPU6050 (21/22)</div>
            <div id="imuVal" class="stat-v">--</div>
          </div>
          <div class="stat-box">
            <div class="stat-k">Pin Robot / Tay cầm</div>
            <div id="batVal" class="stat-v">--</div>
          </div>
          <div class="stat-box">
            <div class="stat-k">Radar 24GHz (23) &amp; Chống rơi</div>
            <div id="safVal" class="stat-v">--</div>
          </div>
          <div class="stat-box">
            <div class="stat-k">Sóng ESP-NOW Tay cầm</div>
            <div id="nowVal" class="stat-v">--</div>
          </div>
        </div>
      </div>

      <div class="card">
        <h3>GPS NEO-6M (16/17) &amp; Micro INMP441 (Tay cầm)</h3>
        <div class="stat-grid">
          <div class="stat-box">
            <div class="stat-k">Trạng thái GPS UART2</div>
            <div id="gpsState" class="stat-v">--</div>
          </div>
          <div class="stat-box">
            <div class="stat-k">Vệ tinh / Gói NMEA</div>
            <div id="gpsMeta" class="stat-v">--</div>
          </div>
          <div class="stat-box" style="grid-column:1/-1">
            <div class="stat-k">Tọa độ (Vĩ độ, Kinh độ)</div>
            <div id="gpsCoord" class="stat-v">--</div>
            <div style="margin-top:6px"><a id="gpsMap" href="#" target="_blank" style="color:#38bdf8;font-size:.82rem;display:none">Mở vị trí trên Google Maps ↗</a></div>
          </div>
        </div>
        <div class="stat-box" style="margin-top:8px">
          <div class="lbl"><span class="stat-k">Micro INMP441 (Tay cầm I2S0)</span><b id="micState">--</b></div>
          <div id="micVal" class="stat-v">RMS: 0.0 | Peak: 0.0</div>
          <div class="meter"><div id="micBar" class="fill" style="background:#38bdf8"></div></div>
        </div>
      </div>
    </div>

    <div class="legs">
      <div class="card">
        <h3>ESP32-CAM (OV3660 — UART1 27/14)</h3>
        <div class="stat-grid">
          <div class="stat-box"><div class="stat-k">Liên kết UART1 CAM</div><div id="camState" class="stat-v">--</div></div>
          <div class="stat-box"><div class="stat-k">Cảnh báo Thị giác</div><div id="camVis" class="stat-v">--</div></div>
        </div>
        <div class="row">
          <div class="stat-k" style="margin-bottom:4px">IP ESP32-CAM (tự cập nhật từ UART1 hoặc nhập tay):</div>
          <input id="camIpInp" class="inp" value="192.168.4.2" placeholder="vd: 192.168.4.2">
        </div>
        <div class="grid">
          <button onclick="camStream()">Xem Stream :81</button>
          <button class="sec" onclick="camSnap()">Chụp 1 Ảnh</button>
          <button class="ok" onclick="cmd('flash_on','Da bat Flash ESP32-CAM')">Flash ON</button>
          <button class="sec" onclick="cmd('flash_off','Da tat Flash ESP32-CAM')">Flash OFF</button>
        </div>
        <div class="cam-wrap">
          <img id="camImg" crossorigin="anonymous" alt="Bấm Xem Stream hoặc Chụp 1 Ảnh từ ESP32-CAM">
          <canvas id="camCvs" style="display:none"></canvas>
        </div>
      </div>

      <div class="card">
        <h3>Nhận Diện Tiền Việt Nam (1.000đ – 500.000đ)</h3>
        <div class="row">
          <div class="stat-k" style="margin-bottom:4px">URL Vision Server (vision_server.py chạy model YOLO vnd_currency.pt):</div>
          <input id="srvUrlInp" class="inp" placeholder="http://192.168.1.100:8000" onchange="localStorage.setItem('srvUrl',this.value)">
        </div>
        <div class="grid">
          <button class="ok" onclick="scanMoneyCamChip()">Quét Tiền (On-Chip ESP32-CAM)</button>
          <button onclick="scanMoneyServer()">Quét Tiền (YOLO Server)</button>
          <button class="sec" onclick="scanMoneyOffline()">Quét Tiền (Offline Web)</button>
        </div>
        <label style="display:flex;align-items:center;gap:8px;font-size:.84rem;margin:6px 0;cursor:pointer">
          <input id="autoMoneyCb" type="checkbox" onchange="toggleAutoMoney(this.checked)"> Tự động quét tiền liên tục (1.5s/lần) &amp; đọc giọng nói
        </label>
        <div id="moneyOut" class="money-res">Sẵn sàng nhận diện tiền</div>
        <div id="moneySub" class="stat-k" style="text-align:center;margin-top:6px">Đặt tờ tiền cách camera 15–30cm đủ sáng rồi bấm quét</div>
      </div>
    </div>
  </div>

<script>
const legNames = [
  {name:'Trái Trước (FL)', ch:[0,1,2]},
  {name:'Phải Trước (FR)', ch:[3,4,5]},
  {name:'Trái Sau (RL)',   ch:[6,7,8]},
  {name:'Phải Sau (RR)',   ch:[9,10,11]}
];
const jointNames = ['Vai (0)', 'Ngang vai (1)', 'Đầu gối (2)'];
let draggingCh = -1;
let servoTimers = {};
let lastEdit = {};
let gaitTimer = null;
let lastGaitEdit = 0;
let ikLeg = 0;
let ikTimer = null;
let curTab = 0;
let refreshTimer = null;
let autoMoneyTimer = null;
let lastSpoken = '';
let lastSpokenAt = 0;

function showTab(n){
  curTab = n;
  for(let i=0;i<4;i++){
    document.getElementById('tab'+i).className = (i===n) ? 'tab active' : 'tab';
    document.getElementById('pane'+i).className = (i===n) ? 'pane active' : 'pane';
  }
  clearInterval(refreshTimer);
  refresh();
  refreshTimer = setInterval(refresh, n===3 ? 450 : 1500);
}

function setMsg(text){
  if(text) document.getElementById('msg').innerText = text;
}

function buildUI(){
  const root = document.getElementById('legs');
  root.innerHTML = '';
  legNames.forEach((leg)=>{
    const card = document.createElement('div');
    card.className = 'card';
    card.innerHTML = `<h3>${leg.name}</h3>`;
    leg.ch.forEach((ch, ji)=>{
      const row = document.createElement('div');
      row.className = 'row';
      row.innerHTML = `
        <div class="lbl">
          <span>CH ${ch} - ${jointNames[ji].replace(/\(\d\)/,'')}</span>
          <span>HT: <b id="v${ch}">90°</b> | Ban đầu: <b class="init-badge" id="s${ch}">90°</b></span>
        </div>
        <input id="r${ch}" type="range" min="0" max="180" value="90"
          onpointerdown="draggingCh=${ch}" onpointerup="draggingCh=-1" onpointercancel="draggingCh=-1"
          oninput="onSlider(${ch}, this.value)">
        <div class="cal">
          <span>Ban đầu:</span>
          <button class="sec" onclick="adjStand(${ch},-5)">-5</button>
          <button class="sec" onclick="adjStand(${ch},-1)">-1</button>
          <input id="si${ch}" type="number" min="0" max="180" value="90" onchange="setStand(${ch}, this.value)">
          <button class="sec" onclick="adjStand(${ch},1)">+1</button>
          <button class="sec" onclick="adjStand(${ch},5)">+5</button>
          <button class="ok" onclick="useCur(${ch})" title="Lấy góc hiện tại làm góc ban đầu">Lấy HT</button>
        </div>
        <div class="cal">
          <span>Trim: <b id="t${ch}">0</b></span>
          <button class="sec" onclick="adjTrim(${ch},-1)">-</button>
          <button class="sec" onclick="adjTrim(${ch},1)">+</button>
          <span>Dir: <b id="d${ch}">+1</b></span>
          <button class="sec" onclick="flipDir(${ch})">Flip</button>
        </div>`;
      card.appendChild(row);
    });
    root.appendChild(card);
  });
}

async function cmd(c, note){
  await fetch('/cmd?c='+encodeURIComponent(c));
  if(note) setMsg(note);
  refresh();
}
function onSlider(ch, val){
  lastEdit[ch] = Date.now();
  document.getElementById('v'+ch).innerText = val+'°';
  clearTimeout(servoTimers[ch]);
  servoTimers[ch] = setTimeout(()=>setServo(ch, val), 35);
}
async function setServo(ch, val){
  await fetch(`/servo?ch=${ch}&a=${val}`);
}
async function setStand(ch, val){
  await fetch(`/cal?ch=${ch}&stand=${encodeURIComponent(val)}`);
  setMsg(`CH ${ch}: da cap nhat goc ban dau = ${val}°. Bam SAVE FLASH de luu.`);
  refresh();
}
async function adjStand(ch, delta){
  await fetch(`/cal?ch=${ch}&dstand=${delta}`);
  setMsg(`CH ${ch}: da chinh goc ban dau (${delta>0?'+':''}${delta}°). Bam SAVE FLASH de luu.`);
  refresh();
}
async function useCur(ch){
  await fetch(`/cal?ch=${ch}&usecur=1`);
  setMsg(`CH ${ch}: da lay goc hien tai lam goc ban dau. Bam SAVE FLASH de luu.`);
  refresh();
}
async function adjTrim(ch, delta){
  await fetch(`/cal?ch=${ch}&dtrim=${delta}`);
  refresh();
}
async function flipDir(ch){
  await fetch(`/cal?ch=${ch}&flip=1`);
  refresh();
}
async function saveCalHeight(){
  const h = document.getElementById('calH').value;
  await fetch(`/cal?calh=${encodeURIComponent(h)}&save=1`);
  setMsg(`Da luu chieu cao dung hieu chuan = ${h} mm vao Flash!`);
  refresh();
}
function onGait(){
  lastGaitEdit = Date.now();
  const h = document.getElementById('gh').value;
  const st = document.getElementById('gst').value;
  const li = document.getElementById('gli').value;
  const ms = document.getElementById('gms').value;
  document.getElementById('ghv').innerText = h + ' mm';
  document.getElementById('gstv').innerText = st + ' mm';
  document.getElementById('gliv').innerText = li + ' mm';
  document.getElementById('gmsv').innerText = ms + ' ms';
  clearTimeout(gaitTimer);
  gaitTimer = setTimeout(()=>{
    fetch(`/gait?h=${h}&st=${st}&li=${li}&ms=${ms}`);
    setMsg(`Gait: h=${h} stride=${st} lift=${li} ms=${ms} (bam SAVE FLASH de luu)`);
  }, 50);
}
function selLeg(l){
  ikLeg = l;
  for(let i=0;i<4;i++){
    document.getElementById('ikL'+i).className = (i===l) ? 'ok' : 'sec';
  }
}
function quickIk(x,y,z){
  document.getElementById('ikx').value = x;
  document.getElementById('iky').value = y;
  document.getElementById('ikz').value = z;
  onIk();
}
function onIk(){
  const x = document.getElementById('ikx').value;
  const y = document.getElementById('iky').value;
  const z = document.getElementById('ikz').value;
  document.getElementById('ikxv').innerText = x + ' mm';
  document.getElementById('ikyv').innerText = y + ' mm';
  document.getElementById('ikzv').innerText = z + ' mm';
  clearTimeout(ikTimer);
  ikTimer = setTimeout(()=>{
    fetch(`/ik?leg=${ikLeg}&x=${x}&y=${y}&z=${z}`);
  }, 40);
}
async function refresh(){
  try{
    const r = await fetch('/status');
    const j = await r.json();
    const imuTxt = (j.imu && j.imu.ok)
      ? (j.imu.fresh ? `MPU6050: R ${j.imu.roll.toFixed(1)}° P ${j.imu.pitch.toFixed(1)}°` : 'MPU6050: STALE/ERR')
      : 'MPU6050: OFF';
    const ussTxt = j.uss
      ? `USS: L ${j.uss.l<350?Math.round(j.uss.l)+'cm':'--'} R ${j.uss.r<350?Math.round(j.uss.r)+'cm':'--'}`
      : 'USS: --';
    document.getElementById('status').innerText =
      `LU9685: ${j.lu9685} | ${imuTxt} | ${ussTxt} | Mode: ${j.mode} | PWM: ${j.enabled?'ON':'OFF'}`;
    if(j.gps && j.mic && j.vision && j.safety){
      const gpsTxt = j.gps.fix ? `GPS:${j.gps.lat.toFixed(5)},${j.gps.lon.toFixed(5)}(${j.gps.sats}s)` : (j.gps.rx ? `GPS:NOFIX(${j.gps.sats}s)` : 'GPS:OFF');
      const micTxt = j.mic.ok ? `MIC:${Math.round(j.mic.rms)}${j.mic.voice?'*':''}` : 'MIC:TAY CẦM';
      const visTxt = j.vision.ok ? `CAM:${j.vision.label}(H${j.vision.hazard})` : 'CAM:OFF';
      const nowTxt = j.espnow && j.espnow.alive ? `HND:${j.espnow.hbat}%` : (j.espnow && j.espnow.failsafe ? 'FAILSAFE!' : 'HND:--');
      document.getElementById('msg').innerText = `${gpsTxt} | ${micTxt} | ${visTxt} | PIN:${j.safety.bat}% | ${nowTxt}`;
    }
    if(j.poses){
      document.getElementById('btnSit').innerText = j.poses.sit ? 'SIT ✓' : 'SIT';
      document.getElementById('btnLie').innerText = j.poses.lie ? 'LIE ✓' : 'LIE';
      document.getElementById('btnWave').innerText = j.poses.wave ? 'WAVE ✓' : 'WAVE';
    }
    const balBtn = document.getElementById('btnBal');
    if(balBtn){
      balBtn.innerText = j.balance ? 'BALANCE: ON' : 'BALANCE: OFF';
      balBtn.className = j.balance ? 'ok' : 'sec';
    }
    const autoBtn = document.getElementById('btnAuto');
    if(autoBtn && j.auto){
      autoBtn.innerText = j.auto.on ? `AUTO: ${j.auto.state}` : 'AUTO: OFF';
      autoBtn.className = j.auto.on ? 'ok' : 'sec';
    }
    const stBtn = document.getElementById('btnSteer');
    if(stBtn && typeof j.steer === 'number'){
      stBtn.innerText = `THANG: ${j.steer>0?'+':''}${j.steer}%`;
    }
    if(j.gait && Date.now() - lastGaitEdit > 1500){
      document.getElementById('gh').value = Math.round(j.gait.h);
      document.getElementById('ghv').innerText = Math.round(j.gait.h) + ' mm';
      document.getElementById('gst').value = Math.round(j.gait.st);
      document.getElementById('gstv').innerText = Math.round(j.gait.st) + ' mm';
      document.getElementById('gli').value = Math.round(j.gait.li);
      document.getElementById('gliv').innerText = Math.round(j.gait.li) + ' mm';
      document.getElementById('gms').value = j.gait.ms;
      document.getElementById('gmsv').innerText = j.gait.ms + ' ms';
    }
    const chEl = document.getElementById('calH');
    if(chEl && typeof j.calH === 'number' && document.activeElement !== chEl){
      chEl.value = Math.round(j.calH);
    }
    j.servos.forEach((s, i)=>{
      if(draggingCh !== i && Date.now() - (lastEdit[i] || 0) > 1000){
        document.getElementById('v'+i).innerText = s.angle+'°';
        const rng = document.getElementById('r'+i);
        rng.min = s.min;
        rng.max = s.max;
        rng.value = s.angle;
      }
      document.getElementById('s'+i).innerText = s.stand+'°';
      const si = document.getElementById('si'+i);
      if(document.activeElement !== si){
        si.min = s.min;
        si.max = s.max;
        si.value = s.stand;
      }
      document.getElementById('t'+i).innerText = (s.trim>=0?'+':'')+s.trim;
      document.getElementById('d'+i).innerText = (s.dir>=0?'+1':'-1');
    });
    if(j.uss){
      const dl = j.uss.l, dr = j.uss.r;
      document.getElementById('ussLVal').innerText = dl<350 ? dl.toFixed(1)+' cm' : 'Thông (>3.5m)';
      document.getElementById('ussRVal').innerText = dr<350 ? dr.toFixed(1)+' cm' : 'Thông (>3.5m)';
      const pl = dl<350 ? Math.max(5, Math.min(100, 100 - dl/2.0)) : 5;
      const pr = dr<350 ? Math.max(5, Math.min(100, 100 - dr/2.0)) : 5;
      const bl = document.getElementById('ussLBar'), br = document.getElementById('ussRBar');
      bl.style.width = pl+'%'; bl.style.background = dl<30 ? '#ef4444' : (dl<60 ? '#f59e0b' : '#22c55e');
      br.style.width = pr+'%'; br.style.background = dr<30 ? '#ef4444' : (dr<60 ? '#f59e0b' : '#22c55e');
    }
    if(j.imu){
      document.getElementById('imuVal').innerText = j.imu.ok ? `R ${j.imu.roll.toFixed(1)}° / P ${j.imu.pitch.toFixed(1)}°` : 'KHÔNG THẤY';
    }
    if(j.safety){
      document.getElementById('batVal').innerText = `Robot ${j.safety.bat}% (${j.safety.volts.toFixed(1)}V) | Tay ${j.espnow?j.espnow.hbat:0}%`;
      const radTxt = j.safety.radar ? 'CÓ NGƯỜI!' : 'Yên';
      const dropTxt = j.safety.pcf ? (j.safety.drop ? 'RƠI!' : 'An toàn') : 'Chưa gắn PCF';
      document.getElementById('safVal').innerText = `Radar: ${radTxt} | ${dropTxt}`;
    }
    if(j.espnow){
      document.getElementById('nowVal').innerText = j.espnow.failsafe ? 'MẤT SÓNG >1s!' : (j.espnow.alive ? 'KẾT NỐI TỐT' : (j.espnow.paired ? 'CHỜ TÍN HIỆU' : 'CHƯA GHÉP'));
    }
    if(j.gps){
      document.getElementById('gpsState').innerText = j.gps.fix ? 'ĐÃ BẮT VỆ TINH' : (j.gps.rx ? 'ĐANG NHẬN NMEA' : 'KHÔNG CÓ DỮ LIỆU');
      document.getElementById('gpsMeta').innerText = `${j.gps.sats} vệ tinh | ${j.gps.sentences||0} gói`;
      document.getElementById('gpsCoord').innerText = j.gps.fix ? `${j.gps.lat.toFixed(6)}, ${j.gps.lon.toFixed(6)}` : 'Chờ ngoài trời để Fix GPS...';
      const gm = document.getElementById('gpsMap');
      if(j.gps.fix){ gm.href = `https://maps.google.com/?q=${j.gps.lat},${j.gps.lon}`; gm.style.display='inline'; }
      else { gm.style.display='none'; }
    }
    if(j.mic){
      document.getElementById('micState').innerText = j.mic.ok ? (j.mic.voice ? 'ĐANG NÓI!' : 'HOẠT ĐỘNG') : 'TRÊN TAY CẦM';
      document.getElementById('micVal').innerText = `RMS: ${j.mic.rms.toFixed(1)} | Peak: ${(j.mic.peak||0).toFixed(1)}`;
      const mb = document.getElementById('micBar');
      mb.style.width = Math.min(100, j.mic.rms)+'%';
      mb.style.background = j.mic.voice ? '#22c55e' : '#38bdf8';
    }
    if(j.vision){
      document.getElementById('camState').innerText = j.vision.ok ? `ONLINE (${j.vision.ip})` : 'OFFLINE UART1';
      document.getElementById('camVis').innerText = j.vision.ok ? `H${j.vision.hazard} · ${j.vision.label} (${j.vision.action||'GO'})` : '--';
      const ipEl = document.getElementById('camIpInp');
      if(j.vision.ok && j.vision.ip && j.vision.ip!=='0.0.0.0' && j.vision.ip!=='AP' && document.activeElement!==ipEl && !ipEl.dataset.edited){
        ipEl.value = j.vision.ip;
      }
    }
  }catch(e){}
}

function speakVN(txt){
  if(!txt) return;
  const now = Date.now();
  if(txt===lastSpoken && now-lastSpokenAt<3000) return;
  lastSpoken = txt; lastSpokenAt = now;
  try{
    if('speechSynthesis' in window){
      window.speechSynthesis.cancel();
      const u = new SpeechSynthesisUtterance(txt);
      u.lang = 'vi-VN'; u.rate = 1.0;
      window.speechSynthesis.speak(u);
    }
  }catch(e){}
}
function getCamIp(){ return document.getElementById('camIpInp').value.trim(); }
function camStream(){
  const ip = getCamIp();
  if(!ip) return;
  document.getElementById('camImg').src = `http://${ip}:81/stream`;
}
function camSnap(){
  const ip = getCamIp();
  if(!ip) return;
  document.getElementById('camImg').src = `http://${ip}/capture?t=${Date.now()}`;
}
async function fetchCamBlob(){
  const ip = getCamIp();
  const r = await fetch(`http://${ip}/capture?t=${Date.now()}`, {mode:'cors'});
  if(!r.ok) throw new Error('Không lấy được ảnh từ ESP32-CAM ('+ip+')');
  return await r.blob();
}
async function scanMoneyCamChip(){
  const out = document.getElementById('moneyOut');
  const sub = document.getElementById('moneySub');
  const ip = getCamIp();
  if(!ip){ out.innerText='Chưa có IP ESP32-CAM!'; return; }
  try{
    out.innerText = 'Đang chạy AI Edge Impulse trên ESP32-CAM...';
    const resp = await fetch(`http://${ip}/money`, {mode:'cors'});
    if(!resp.ok) throw new Error('HTTP '+resp.status);
    const d = await resp.json();
    if(d.ok){
      out.style.borderColor='#22c55e'; out.style.color='#34d399';
      out.innerText = `${Number(d.denom).toLocaleString('vi-VN')} VNĐ (${Math.round((d.confidence||0)*100)}%)`;
      sub.innerText = `Tờ ${d.tts_vi} · Nguồn: ${d.source} (EI:${d.ei_label||'--'}@${Math.round((d.ei_conf||0)*100)}%) · ${d.infer_ms} ms`;
      speakVN(`Tờ ${d.tts_vi}`);
    }else{
      out.style.borderColor='#f59e0b'; out.style.color='#fbbf24';
      out.innerText = d.tts_vi || 'Chưa nhận diện được tờ tiền';
      sub.innerText = `On-Chip (${d.infer_ms} ms) — Giữ tiền phẳng, đủ sáng hoặc bật Flash`;
    }
  }catch(e){
    out.style.borderColor='#ef4444'; out.style.color='#f87171';
    out.innerText = 'Không gọi được /money trên ESP32-CAM';
    sub.innerText = e.message;
  }
}
async function scanMoneyServer(){
  const out = document.getElementById('moneyOut');
  const sub = document.getElementById('moneySub');
  const srv = document.getElementById('srvUrlInp').value.trim().replace(/\/$/,'');
  if(!srv){ out.innerText='Chưa nhập URL Server!'; return; }
  try{
    out.innerText = 'Đang chụp & gửi YOLO Server...';
    const blob = await fetchCamBlob();
    document.getElementById('camImg').src = URL.createObjectURL(blob);
    const resp = await fetch(`${srv}/api/money/detect`, {method:'POST', body:blob});
    const d = await resp.json();
    if(d.detected){
      out.style.borderColor='#22c55e'; out.style.color='#34d399';
      out.innerText = `${d.display} (${Math.round((d.confidence||0)*100)}%)`;
      sub.innerText = `${d.tts} · Nguồn: ${d.source} · ${d.latency_ms} ms`;
      speakVN(d.tts);
    }else{
      out.style.borderColor='#f59e0b'; out.style.color='#fbbf24';
      out.innerText = d.tts || 'Không thấy tờ tiền';
      sub.innerText = 'Thử giữ tiền phẳng, đủ sáng và quét lại';
    }
  }catch(e){
    out.style.borderColor='#ef4444'; out.style.color='#f87171';
    out.innerText = 'Lỗi kết nối Server AI';
    sub.innerText = e.message + ' — Thử dùng nút Quét Tiền (Offline Web)';
  }
}
function rgb2hsv(r,g,b){
  r/=255; g/=255; b/=255;
  const mx=Math.max(r,g,b), mn=Math.min(r,g,b), d=mx-mn;
  let h=0;
  if(d!==0){
    if(mx===r) h=((g-b)/d)%6;
    else if(mx===g) h=(b-r)/d+2;
    else h=(r-g)/d+4;
    h*=30; if(h<0) h+=180;
  }
  return [h, mx===0?0:(d/mx)*255, mx*255];
}
async function scanMoneyOffline(){
  const out = document.getElementById('moneyOut');
  const sub = document.getElementById('moneySub');
  try{
    const blob = await fetchCamBlob();
    const url = URL.createObjectURL(blob);
    const imgEl = document.getElementById('camImg');
    imgEl.src = url;
    await new Promise((res,rej)=>{ imgEl.onload=res; imgEl.onerror=rej; });
    const cvs = document.getElementById('camCvs');
    const w=160, h=120; cvs.width=w; cvs.height=h;
    const ctx = cvs.getContext('2d');
    ctx.drawImage(imgEl,0,0,w,h);
    const data = ctx.getImageData(0,0,w,h).data;
    const profs = [
      {d:'500.000 VND',tts:'Tờ năm trăm nghìn đồng',h1:[82,102],s:[32,255],v:[35,245],pw:1.3,chk:(r,g,b)=>b>=0.88*r&&g>=0.88*r},
      {d:'200.000 VND',tts:'Tờ hai trăm nghìn đồng',h1:[0,15],h2:[166,180],s:[42,255],v:[40,245],pw:1.3,chk:(r,g,b)=>r>=1.12*g&&r>=1.12*b},
      {d:'100.000 VND',tts:'Tờ một trăm nghìn đồng',h1:[38,80],s:[32,255],v:[35,240],pw:1.3,chk:(r,g,b)=>g>=1.02*r&&g>=1.02*b},
      {d:'50.000 VND',tts:'Tờ năm mươi nghìn đồng',h1:[135,166],s:[32,255],v:[40,250],pw:1.3,chk:(r,g,b)=>r>=1.02*g&&b>=0.85*g},
      {d:'20.000 VND',tts:'Tờ hai mươi nghìn đồng',h1:[103,132],s:[42,255],v:[40,250],pw:1.3,chk:(r,g,b)=>b>=1.05*r},
      {d:'10.000 VND',tts:'Tờ mười nghìn đồng',h1:[16,35],s:[45,255],v:[40,240],pw:1.3,chk:(r,g,b)=>r>=1.05*b&&g>=0.95*b},
      {d:'5.000 VND',tts:'Tờ năm nghìn đồng',h1:[96,126],s:[20,75],v:[45,220],pw:0.95,chk:(r,g,b)=>b>=0.95*r},
      {d:'2.000 VND',tts:'Tờ hai nghìn đồng',h1:[12,32],s:[20,65],v:[45,220],pw:0.95,chk:(r,g,b)=>r>=1.05*b},
      {d:'1.000 VND',tts:'Tờ một nghìn đồng',h1:[70,105],s:[10,55],v:[45,220],pw:0.95,chk:(r,g,b)=>true}
    ];
    let best=null, bestScore=0;
    const x0=Math.floor(w*0.15), x1=Math.floor(w*0.85), y0=Math.floor(h*0.15), y1=Math.floor(h*0.85);
    let edgeSum=0, totPx=0;
    for(let y=y0;y<y1-1;y++){
      for(let x=x0;x<x1-1;x++){
        const i=(y*w+x)*4, i2=(y*w+x+1)*4;
        edgeSum += Math.abs(data[i]-data[i2])+Math.abs(data[i+1]-data[i2+1]);
        totPx++;
      }
    }
    if(edgeSum/Math.max(1,totPx) < 12){
      out.style.borderColor='#f59e0b'; out.style.color='#fbbf24';
      out.innerText='Khung hình quá phẳng/mờ'; sub.innerText='Đưa tờ tiền vào giữa camera'; return;
    }
    for(const p of profs){
      let cnt=0, sr=0, sg=0, sb=0;
      for(let y=y0;y<y1;y++){
        for(let x=x0;x<x1;x++){
          const i=(y*w+x)*4, r=data[i], g=data[i+1], b=data[i+2];
          const [hv,sv,vv]=rgb2hsv(r,g,b);
          const hOk=(hv>=p.h1[0]&&hv<=p.h1[1])||(p.h2&&hv>=p.h2[0]&&hv<=p.h2[1]);
          if(hOk&&sv>=p.s[0]&&sv<=p.s[1]&&vv>=p.v[0]&&vv<=p.v[1]){ cnt++; sr+=r; sg+=g; sb+=b; }
        }
      }
      if(cnt>totPx*0.14 && p.chk(sr/cnt, sg/cnt, sb/cnt)){
        const sc = cnt * p.pw;
        if(sc>bestScore){ bestScore=sc; best=p; }
      }
    }
    if(best){
      out.style.borderColor='#22c55e'; out.style.color='#34d399';
      out.innerText = `${best.d} (Offline HSV)`;
      sub.innerText = `${best.tts} · Khớp ${Math.round(bestScore)} điểm`;
      speakVN(best.tts);
    }else{
      out.style.borderColor='#f59e0b'; out.style.color='#fbbf24';
      out.innerText='Chưa nhận ra mệnh giá'; sub.innerText='Chỉnh ánh sáng hoặc dùng YOLO Server';
    }
  }catch(e){
    out.style.borderColor='#ef4444'; out.style.color='#f87171';
    out.innerText='Không kết nối được ESP32-CAM'; sub.innerText=e.message;
  }
}
function toggleAutoMoney(on){
  clearInterval(autoMoneyTimer);
  if(on){
    const srv=document.getElementById('srvUrlInp').value.trim();
    autoMoneyTimer=setInterval(()=> srv ? scanMoneyServer() : scanMoneyCamChip(), 1500);
  }
}
document.getElementById('camIpInp').addEventListener('input', e=>{ e.target.dataset.edited='1'; });
document.getElementById('srvUrlInp').value = localStorage.getItem('srvUrl') || '';

buildUI();
refresh();
refreshTimer = setInterval(refresh, 1500);
</script>
</body>
</html>
)rawliteral";

WebController::WebController(Quadruped &dog, LU9685Driver &driver, MPU6050IMU &imu,
                             DualUltrasonic &uss, AutoAvoid &autoAvoid)
    : _dog(dog), _driver(driver), _imu(imu), _uss(uss), _autoAvoid(autoAvoid),
      _telem(nullptr), _vision(nullptr), _server(80), _lastWebActivityMs(0), _watchdogArmed(false) {}

void WebController::touchActivity() {
  _lastWebActivityMs = millis();
}

void WebController::begin(const char *apSsid, const char *apPass,
                          const char *staSsid, const char *staPass) {
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_17dBm);

  int apCh = ESPNOW_CHANNEL;
  if (staSsid && staSsid[0] != '\0') {
    Serial.printf("[WiFi] Connecting to %s...\n", staSsid);
    WiFi.begin(staSsid, staPass ? staPass : "");
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 6500) {
      delay(200);
    }
    if (WiFi.status() == WL_CONNECTED) {
      apCh = static_cast<int>(WiFi.channel());
      Serial.printf("[WiFi] Connected to %s! IP: %s (ch=%d)\n",
                    staSsid, WiFi.localIP().toString().c_str(), apCh);
      if (MDNS.begin("robotdog")) {
        MDNS.addService("http", "tcp", 80);
        Serial.println(F("[mDNS] http://robotdog.local ready"));
      }
    } else {
      WiFi.disconnect(false);
      Serial.printf("[WiFi] %s not reachable -> using AP mode (ch=%d)\n", staSsid, apCh);
    }
  }

  WiFi.softAP(apSsid, apPass, apCh);
  _lastWebActivityMs = millis();

  _server.on("/", HTTP_GET, [this]() { handleRoot(); });
  _server.on("/status", HTTP_GET, [this]() { handleStatus(); });
  _server.on("/cmd", HTTP_GET, [this]() { handleCmd(); });
  _server.on("/servo", HTTP_GET, [this]() { handleServo(); });
  _server.on("/cal", HTTP_GET, [this]() { handleCal(); });
  _server.on("/gait", HTTP_GET, [this]() { handleGait(); });
  _server.on("/ik", HTTP_GET, [this]() { handleIk(); });
  _server.begin();
}

void WebController::handleClient() {
  _server.handleClient();
  // Safety watchdog: if walking was started via Web (not autonomous AUTO) and no HTTP activity arrives for 5s,
  // stop gait gracefully to STAND (keep PWM ON so robot does not collapse).
  if (_watchdogArmed && !_autoAvoid.isEnabled() && _dog.isWalkingMode() && (millis() - _lastWebActivityMs > 5000)) {
    _watchdogArmed = false;
    _dog.setMode(RobotMode::POSE);
    Serial.println(F("[WATCHDOG] Web link lost (>5s) -> STOP GAIT (STAND)"));
  }
}

void WebController::handleRoot() {
  touchActivity();
  _server.send_P(200, "text/html", INDEX_HTML);
}

void WebController::handleStatus() {
  touchActivity();
  String lu = "DISCONNECTED";
  if (_driver.getTransport() == LU9685Driver::Transport::I2C) {
    if (_driver.hasCommError()) {
      lu = "I2C ERR";
    } else {
      char buf[24];
      snprintf(buf, sizeof(buf), "I2C 0x%02X", _driver.getAddress());
      lu = buf;
    }
  } else if (_driver.getTransport() == LU9685Driver::Transport::UART) {
    lu = "UART";
  }

  String json = "{";
  json += "\"lu9685\":\"" + lu + "\",";
  json += "\"mode\":\"" + String(_dog.getModeName()) + "\",";
  json += "\"enabled\":" + String(_dog.isEnabled() ? "true" : "false") + ",";
  json += "\"balance\":" + String(_dog.isBalanceEnabled() ? "true" : "false") + ",";
  json += "\"steer\":" + String(_dog.getSteerTrim()) + ",";
  json += "\"calH\":" + String(_dog.getCalibStandHeight(), 1) + ",";
  json += "\"gait\":{\"h\":" + String(_dog.getStandHeight(), 1) +
          ",\"st\":" + String(_dog.getStride(), 1) +
          ",\"li\":" + String(_dog.getStepHeight(), 1) +
          ",\"ms\":" + String(_dog.getCycleMs()) + "},";
  json += "\"imu\":{\"ok\":" + String(_imu.isConnected() ? "true" : "false") +
          ",\"fresh\":" + String(_imu.isDataFresh(200) ? "true" : "false") +
          ",\"ageMs\":" + String(_imu.getLastSampleAgeMs()) +
          ",\"roll\":" + String(_imu.getRoll(), 2) +
          ",\"pitch\":" + String(_imu.getPitch(), 2) + "},";
  json += "\"uss\":{\"l\":" + String(_uss.getLeftCm(), 1) +
          ",\"r\":" + String(_uss.getRightCm(), 1) + "},";
  json += "\"auto\":{\"on\":" + String(_autoAvoid.isEnabled() ? "true" : "false") +
          ",\"state\":\"" + String(_autoAvoid.getStateName()) + "\"},";
  json += "\"poses\":{\"sit\":" + String(_dog.hasSitPose() ? "true" : "false") +
          ",\"lie\":" + String(_dog.hasLiePose() ? "true" : "false") +
          ",\"wave\":" + String(_dog.hasWavePose() ? "true" : "false") + "},";
  if (_telem) {
    json += "\"gps\":{\"rx\":" + String(_telem->gpsRx ? "true" : "false") +
            ",\"fix\":" + String(_telem->gpsFix ? "true" : "false") +
            ",\"lat\":" + String(_telem->gpsLat, 6) +
            ",\"lon\":" + String(_telem->gpsLon, 6) +
            ",\"sats\":" + String(_telem->gpsSats) +
            ",\"sentences\":" + String(_telem->gpsSentences) + "},";
    json += "\"mic\":{\"ok\":" + String(_telem->micOk ? "true" : "false") +
            ",\"rms\":" + String(_telem->micRms, 1) +
            ",\"peak\":" + String(_telem->micPeak, 1) +
            ",\"voice\":" + String(_telem->micVoice ? "true" : "false") + "},";
    json += "\"vision\":{\"ok\":" + String(_telem->camConnected ? "true" : "false") +
            ",\"hazard\":" + String(_telem->visHazard) +
            ",\"dir\":\"" + _telem->visDir + "\"" +
            ",\"action\":\"" + _telem->visAction + "\"" +
            ",\"label\":\"" + _telem->visLabel + "\"" +
            ",\"ip\":\"" + _telem->camIp + "\"},";
    json += "\"safety\":{\"pcf\":" + String(_telem->pcfOk ? "true" : "false") +
            ",\"drop\":" + String(_telem->dropAlert ? "true" : "false") +
            ",\"pir\":" + String(_telem->pirAlert ? "true" : "false") +
            ",\"radar\":" + String(_telem->radarHuman ? "true" : "false") +
            ",\"bat\":" + String(_telem->batPct) +
            ",\"volts\":" + String(_telem->batVolts, 2) + "},";
    json += "\"espnow\":{\"paired\":" + String(_telem->espNowPaired ? "true" : "false") +
            ",\"alive\":" + String(_telem->espNowAlive ? "true" : "false") +
            ",\"failsafe\":" + String(_telem->failsafe ? "true" : "false") +
            ",\"hbat\":" + String(_telem->handleBatPct) +
            ",\"opMode\":" + String(_telem->opMode) + "},";
  }
  json += "\"servos\":[";
  for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
    const ServoConfig &c = _dog.getServoConfig(i);
    if (i > 0) {
      json += ",";
    }
    json += "{\"angle\":" + String(_dog.getCurrentRawAngle(i)) +
            ",\"stand\":" + String(c.standAngle) +
            ",\"trim\":" + String(c.trim) +
            ",\"dir\":" + String(c.direction) +
            ",\"min\":" + String(c.minAngle) +
            ",\"max\":" + String(c.maxAngle) + "}";
  }
  json += "]}";
  _server.send(200, "application/json", json);
}

void WebController::handleCmd() {
  touchActivity();
  if (!_server.hasArg("c")) {
    _server.send(400, "text/plain", "Missing command");
    return;
  }
  String c = _server.arg("c");
  if (c == "home") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = false;
    _dog.moveToHome();
  } else if (c == "stand") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = false;
    _dog.moveToStand();
  } else if (c == "sit") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = false;
    _dog.moveToSit();
  } else if (c == "lie") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = false;
    _dog.moveToLie();
  } else if (c == "wave") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = false;
    _dog.waveHello();
  } else if (c == "walk") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = true;
    _dog.setMode(RobotMode::WALK_FWD);
  } else if (c == "crawl") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = true;
    _dog.setMode(RobotMode::CRAWL_FWD);
  } else if (c == "back") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = true;
    _dog.setMode(RobotMode::WALK_BACK);
  } else if (c == "left") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = true;
    _dog.setMode(RobotMode::TURN_LEFT);
  } else if (c == "right") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = true;
    _dog.setMode(RobotMode::TURN_RIGHT);
  } else if (c == "sleft") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = true;
    _dog.setMode(RobotMode::STRAFE_LEFT);
  } else if (c == "sright") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = true;
    _dog.setMode(RobotMode::STRAFE_RIGHT);
  } else if (c == "auto") {
    bool nextEn = !_autoAvoid.isEnabled();
    _watchdogArmed = false;
    _autoAvoid.setEnabled(nextEn);
    if (!nextEn) {
      _dog.setMode(RobotMode::POSE);
    }
  } else if (c == "stop") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = false;
    _dog.setMode(RobotMode::POSE);
  } else if (c == "off") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = false;
    _dog.disableAllServos();
  } else if (c == "capture") {
    _dog.captureCurrentAsStand();
  } else if (c == "capsit") {
    _dog.captureCurrentAsSit();
    _dog.saveCalibration();
  } else if (c == "caplie") {
    _dog.captureCurrentAsLie();
    _dog.saveCalibration();
  } else if (c == "capwave") {
    _dog.captureCurrentAsWave();
    _dog.saveCalibration();
  } else if (c == "imucal") {
    if (!_imu.calibrate(80)) {
      _server.send(503, "text/plain", "IMU not connected");
      return;
    }
  } else if (c == "balance") {
    if (!_dog.isBalanceEnabled() && !_imu.isDataFresh(200)) {
      _server.send(503, "text/plain", "IMU stale or disconnected");
      return;
    }
    _dog.setBalanceEnabled(!_dog.isBalanceEnabled());
  } else if (c == "steer_l") {
    _dog.setSteerTrim(_dog.getSteerTrim() - 2);
    _dog.saveCalibration();
  } else if (c == "steer_r") {
    _dog.setSteerTrim(_dog.getSteerTrim() + 2);
    _dog.saveCalibration();
  } else if (c == "steer_0") {
    _dog.setSteerTrim(0);
    _dog.saveCalibration();
  } else if (c == "save") {
    _dog.saveCalibration();
  } else if (c == "resetcal") {
    _dog.resetCalibration();
  } else if (c == "flash_on") {
    if (_vision) _vision->sendCommand("FLASH:1");
  } else if (c == "flash_off") {
    if (_vision) _vision->sendCommand("FLASH:0");
  } else {
    _server.send(400, "text/plain", "Unknown command");
    return;
  }
  _server.send(200, "text/plain", "OK");
}

void WebController::handleServo() {
  touchActivity();
  if (!_server.hasArg("ch") || !_server.hasArg("a")) {
    _server.send(400, "text/plain", "Missing ch/a");
    return;
  }
  int ch = _server.arg("ch").toInt();
  int a = _server.arg("a").toInt();
  if (ch < 0 || ch >= NUM_SERVOS || a < 0 || a > 180) {
    _server.send(400, "text/plain", "Invalid ch or angle");
    return;
  }
  _autoAvoid.setEnabled(false);
  _watchdogArmed = false;
  bool ok = _dog.setRawServo(static_cast<uint8_t>(ch), static_cast<uint8_t>(a));
  _server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "LU9685 write failed");
}

void WebController::handleCal() {
  touchActivity();
  if (_server.hasArg("calh")) {
    _dog.setCalibStandHeight(_server.arg("calh").toFloat());
    if (_server.hasArg("save")) {
      _dog.saveCalibration();
    }
    _server.send(200, "text/plain", "OK");
    return;
  }
  if (!_server.hasArg("ch")) {
    _server.send(400, "text/plain", "Missing ch");
    return;
  }
  int ch = _server.arg("ch").toInt();
  if (ch < 0 || ch >= NUM_SERVOS) {
    _server.send(400, "text/plain", "Invalid ch");
    return;
  }
  const ServoConfig &c = _dog.getServoConfig(static_cast<uint8_t>(ch));
  if (_server.hasArg("stand")) {
    int val = constrain(_server.arg("stand").toInt(), 0, 180);
    _dog.setServoStandAngle(static_cast<uint8_t>(ch), static_cast<uint8_t>(val), true);
  }
  if (_server.hasArg("dstand")) {
    int val = constrain(static_cast<int>(c.standAngle) + _server.arg("dstand").toInt(), 0, 180);
    _dog.setServoStandAngle(static_cast<uint8_t>(ch), static_cast<uint8_t>(val), true);
  }
  if (_server.hasArg("usecur")) {
    _dog.setServoStandAngle(static_cast<uint8_t>(ch),
                            _dog.getCurrentRawAngle(static_cast<uint8_t>(ch)), false);
  }
  if (_server.hasArg("dtrim")) {
    int t = constrain(static_cast<int>(c.trim) + _server.arg("dtrim").toInt(), -45, 45);
    _dog.setServoTrim(static_cast<uint8_t>(ch), static_cast<int8_t>(t));
  }
  if (_server.hasArg("flip")) {
    _dog.setServoDirection(static_cast<uint8_t>(ch), -c.direction);
  }
  _server.send(200, "text/plain", "OK");
}

void WebController::handleGait() {
  touchActivity();
  float h = _server.hasArg("h") ? _server.arg("h").toFloat() : _dog.getStandHeight();
  float st = _server.hasArg("st") ? _server.arg("st").toFloat() : _dog.getStride();
  float li = _server.hasArg("li") ? _server.arg("li").toFloat() : _dog.getStepHeight();
  int msRaw = _server.hasArg("ms") ? _server.arg("ms").toInt() : static_cast<int>(_dog.getCycleMs());
  if (msRaw < 300 || msRaw > 3000) {
    msRaw = constrain(msRaw, 300, 3000);
  }
  _dog.setGaitParams(h, st, li, static_cast<uint16_t>(msRaw));
  _server.send(200, "text/plain", "OK");
}

void WebController::handleIk() {
  touchActivity();
  if (!_server.hasArg("leg")) {
    _server.send(400, "text/plain", "Missing leg");
    return;
  }
  int leg = _server.arg("leg").toInt();
  if (leg < 0 || leg >= NUM_LEGS) {
    _server.send(400, "text/plain", "Invalid leg");
    return;
  }
  _autoAvoid.setEnabled(false);
  _watchdogArmed = false;
  float x = _server.hasArg("x") ? _server.arg("x").toFloat() : 0.0f;
  float y = _server.hasArg("y") ? _server.arg("y").toFloat() : 0.0f;
  float z = _server.hasArg("z") ? _server.arg("z").toFloat() : _dog.getStandHeight();
  bool ok = _dog.setManualLegFoot(static_cast<LegIndex>(leg), FootTarget{x, y, z});
  _server.send(200, "text/plain", ok ? "OK" : "CLAMPED");
}
