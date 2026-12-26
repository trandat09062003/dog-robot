#include "WebController.h"
#include <ESPmDNS.h>

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 Robot Dog - PCA9685</title>
<style>
  *{box-sizing:border-box}
  body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#f1f5f9;margin:0;padding:10px;max-width:1100px;margin-inline:auto}
  .top{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:8px;margin-bottom:8px}
  h1{font-size:1.1rem;margin:0;color:#38bdf8}
  .top-act{display:flex;gap:6px}
  .top-act button{padding:7px 12px;font-size:.8rem}
  .badge{display:block;padding:6px 10px;border-radius:8px;font-size:.78rem;background:#1e293b;border:1px solid #334155;margin-bottom:6px}
  .hint{font-size:.78rem;color:#94a3b8;margin-bottom:10px;min-height:1.1em}
  .tabs{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-bottom:12px;background:#1e293b;padding:4px;border-radius:10px}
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
  button.cmd-on{background:#16a34a !important;border:2px solid #facc15 !important;box-shadow:0 0 12px rgba(34,197,94,.75);color:#fff !important}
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
  .btn-ind{padding:8px;border-radius:8px;background:#0f172a;border:1px solid #334155;text-align:center;font-size:.82rem;font-weight:700;color:#94a3b8}
  .btn-ind.on{background:#065f46;border-color:#22c55e;color:#fff}
  .btn-ind.sos{background:#991b1b;border-color:#ef4444;color:#fff}
  button{min-height:48px;font-size:.95rem}
  button:focus-visible,input:focus-visible{outline:3px solid #facc15;outline-offset:2px}
  .mode-bar{display:grid;grid-template-columns:repeat(auto-fit,minmax(160px,1fr));gap:8px;margin-bottom:10px}
  .mode-bar button{min-height:58px;font-size:1.05rem;font-weight:800;border:2px solid #475569}
  .mode-bar button.active-mode{border-color:#facc15;box-shadow:0 0 0 2px #facc15}
</style>
</head>
<body>
  <div class="top">
    <h1>Robot Dog Dẫn Đường (ESP32 + PCA9685)</h1>
    <div class="top-act">
      <button class="stop" onclick="cmd('stop','Đã dừng đứng yên')" aria-label="Dừng khẩn cấp robot đứng yên">■ DỪNG (SPACE)</button>
      <button class="warn" onclick="cmd('off','Đã tắt nguồn PWM servo')" aria-label="Ngắt PWM toàn bộ 12 servo">OFF PWM</button>
    </div>
  </div>
  <div class="mode-bar" role="group" aria-label="Chọn chế độ vận hành chính">
    <button id="btnModeAuto" class="sec" onclick="cmd('mode_auto','Đã bật chế độ tự động dẫn đường')" aria-label="Chế độ tự động: robot tự bước đi và tự tránh vật cản">🤖 CHẾ ĐỘ TỰ ĐỘNG (A)</button>
    <button id="btnModeManual" class="ok active-mode" onclick="cmd('mode_manual','Đã chuyển sang chế độ điều khiển thủ công')" aria-label="Chế độ thủ công: điều khiển bằng nút bấm hoặc tay cầm">🕹️ CHẾ ĐỘ THỦ CÔNG (M)</button>
  </div>
  <div id="msg" class="hint" role="status" aria-live="polite">Phím tắt: Space = Dừng, Mũi tên = Đi/Quay, A = Tự động, M = Thủ công, 1–6 = Đổi Tab.</div>

  <div class="tabs" role="tablist" aria-label="Các màn hình điều khiển và kiểm tra 3 mạch ESP32">
    <button id="tab0" class="tab active" role="tab" aria-selected="true" onclick="showTab(0)">1. Điều khiển</button>
    <button id="tab1" class="tab" role="tab" aria-selected="false" onclick="showTab(1)">2. Dáng đi &amp; IK</button>
    <button id="tab2" class="tab" role="tab" aria-selected="false" onclick="showTab(2)">3. Hiệu chuẩn</button>
    <button id="tab3" class="tab" role="tab" aria-selected="false" onclick="showTab(3)">4. ESP32 Chính</button>
    <button id="tab4" class="tab" role="tab" aria-selected="false" onclick="showTab(4)">5. ESP32-CAM</button>
    <button id="tab5" class="tab" role="tab" aria-selected="false" onclick="showTab(5)">6. ESP32 Tay cầm</button>
  </div>

  <!-- TAB 0: DIEU KHIEN -->
  <div id="pane0" class="pane active">
    <div class="card">
      <h3>Di chuyển (D-Pad)</h3>
      <div class="dpad">
        <button class="sec" data-cmd="sleft" onclick="cmd('sleft','Đang đi ngang trái')" aria-label="Đi ngang sang trái">↖ NGANG TRÁI</button>
        <button data-cmd="walk" onclick="cmd('walk','Đang đi tới')" aria-label="Đi tới phía trước">▲ ĐI TỚI</button>
        <button class="sec" data-cmd="sright" onclick="cmd('sright','Đang đi ngang phải')" aria-label="Đi ngang sang phải">NGANG PHẢI ↗</button>
        <button data-cmd="left" onclick="cmd('left','Đang rẽ trái')" aria-label="Quay sang trái">◄ RẼ TRÁI</button>
        <button class="stop" data-cmd="stop" onclick="cmd('stop','Đã dừng lại')" aria-label="Dừng lại và đứng yên">■ DỪNG LẠI</button>
        <button data-cmd="right" onclick="cmd('right','Đang rẽ phải')" aria-label="Quay sang phải">RẼ PHẢI ►</button>
        <button class="sec" data-cmd="crawl" onclick="cmd('crawl','Đang bước chậm ba chân')" aria-label="Bước chậm ba chân bám sàn">BƯỚC CHẬM</button>
        <button data-cmd="back" onclick="cmd('back','Đang đi lùi')" aria-label="Đi lùi về sau">▼ ĐI LÙI</button>
        <button id="btnBal" class="sec" onclick="cmd('balance','Đã bật hoặc tắt tự cân bằng')" aria-label="Bật hoặc tắt tự cân bằng theo cảm biến nghiêng">CÂN BẰNG: OFF</button>
      </div>
    </div>

    <div class="card">
      <h3>Tư thế nhanh</h3>
      <div class="grid">
        <button class="ok" data-cmd="stand" onclick="cmd('stand','Robot đang đứng thẳng')" aria-label="Tư thế đứng thẳng">ĐỨNG (STAND)</button>
        <button id="btnSit" class="sec" data-cmd="sit" onclick="cmd('sit','Robot đang ngồi xuống')" aria-label="Tư thế ngồi">NGỒI (SIT)</button>
        <button id="btnLie" class="sec" data-cmd="lie" onclick="cmd('lie','Robot đang nằm xuống')" aria-label="Tư thế nằm">NẰM (LIE)</button>
        <button id="btnWave" class="sec" data-cmd="wave" onclick="cmd('wave','Robot đang vẫy chân chào')" aria-label="Vẫy chân chào">CHÀO (WAVE)</button>
        <button class="sec" data-cmd="home" onclick="cmd('home','Đã đưa 12 servo về góc giữa')" aria-label="Đưa tất cả servo về góc 90 độ">HOME 90°</button>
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

    <div class="card">
      <h3>2 Servo Phân Loại Lỗi Linh Kiện (PCA9685 CH 12 &amp; CH 13)</h3>
      <div class="grid" style="margin-bottom:8px">
        <button class="warn" data-sort="1" style="min-height:54px;font-size:.95rem" onclick="cmd('sort_missing','Gạt lỗi Thiếu linh kiện (CH 12)')">
          ⚠️ THIẾU LINH KIỆN (CH 12)<br><small id="sortMissCnt">Đã gạt: 0</small>
        </button>
        <button class="stop" data-sort="2" style="min-height:54px;font-size:.95rem" onclick="cmd('sort_misplaced','Gạt lỗi Sai vị trí linh kiện (CH 13)')">
          🔄 SAI VỊ TRÍ (CH 13)<br><small id="sortMisCnt">Đã gạt: 0</small>
        </button>
      </div>
      <div class="row">
        <div class="lbl"><span>CH 12 · Thiếu linh kiện</span><b id="v12">0°</b></div>
        <input id="r12" type="range" min="0" max="180" value="0" oninput="document.getElementById('v12').innerText=this.value+'°';setServo(12,this.value)">
      </div>
      <div class="row">
        <div class="lbl"><span>CH 13 · Sai vị trí</span><b id="v13">0°</b></div>
        <input id="r13" type="range" min="0" max="180" value="0" oninput="document.getElementById('v13').innerText=this.value+'°';setServo(13,this.value)">
      </div>
      <div class="cal">
        <span>Góc nghỉ:</span><input id="sortIdleInp" type="number" min="0" max="180" value="0">
        <span>Góc gạt:</span><input id="sortPushInp" type="number" min="0" max="180" value="90">
        <button class="ok" onclick="saveSortCfg()">Lưu góc</button>
        <button class="sec" onclick="cmd('sort_reset','Đã reset 2 servo phân loại')">Reset</button>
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

  <!-- TAB 3: ESP32 CHINH (MAIN) -->
  <div id="pane3" class="pane">
    <div class="legs">
      <div class="card">
        <h3>Cảm biến &amp; Phần cứng trên ESP32 Chính</h3>
        <div class="stat-grid">
          <div class="stat-box">
            <div class="stat-k">Mạch 12 Servo PCA9685 (25/26)</div>
            <div id="luState" class="stat-v">--</div>
          </div>
          <div class="stat-box">
            <div class="stat-k">IMU MPU6050 (21/22)</div>
            <div id="imuVal" class="stat-v">--</div>
          </div>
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
            <div class="stat-k">Siêu âm Sau HY-SRF05 (13/5)</div>
            <div id="ussBVal" class="stat-v">-- cm</div>
            <div class="meter"><div id="ussBBar" class="fill"></div></div>
          </div>
          <div class="stat-box">
            <div class="stat-k">Radar 24GHz (23) &amp; Chống rơi</div>
            <div id="safVal" class="stat-v">--</div>
          </div>
          <div class="stat-box">
            <div class="stat-k">Pin Robot (36) / Tay cầm</div>
            <div id="batVal" class="stat-v">--</div>
          </div>
        </div>
      </div>

      <div class="card">
        <h3>GPS NEO-6M (16/17) &amp; Loa DFPlayer (15/4)</h3>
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
          <div class="stat-box" style="grid-column:1/-1">
            <div class="stat-k">Loa DFPlayer Mini (TX=15, RX=4)</div>
            <div id="dfpState" class="stat-v">--</div>
            <div class="grid" style="margin-top:8px;margin-bottom:0">
              <button class="ok" onclick="cmd('dfp1','Đang phát âm thanh thử số 1')">Test Loa (Track 1)</button>
              <button class="sec" onclick="cmd('dfp2','Đang phát âm thanh thử số 2')">Test Loa (Track 2)</button>
              <button class="sec" onclick="cmd('vol22','Âm lượng vừa 22')">Loa Vừa (22)</button>
              <button class="ok" onclick="cmd('vol28','Âm lượng to 28')">Loa To (28)</button>
              <button class="ok" onclick="cmd('vol30','Âm lượng tối đa 30')">Loa Max (30)</button>
            </div>
          </div>
          <div class="stat-box" style="grid-column:1/-1">
            <div class="stat-k">Cảnh báo Gmail (SMTP qua Wi-Fi Router)</div>
            <div id="mailState" class="stat-v">--</div>
            <div class="grid" style="margin-top:8px;margin-bottom:0">
              <button class="ok" onclick="cmd('mailtest','Đang gửi email thử về Gmail (chờ ~3s)...')">Gửi Thử Gmail Ngay</button>
            </div>
          </div>
        </div>
      </div>
    </div>
  </div>

  <!-- TAB 4: ESP32-CAM (OV3660) -->
  <div id="pane4" class="pane">
    <div class="legs">
      <div class="card">
        <h3>ESP32-CAM (OV3660 — UART1 27/14)</h3>
        <div class="stat-grid">
          <div class="stat-box"><div class="stat-k">Liên kết UART1 &amp; Wi-Fi CAM</div><div id="camState" class="stat-v">--</div></div>
          <div class="stat-box"><div class="stat-k">Cảnh báo Thị giác</div><div id="camVis" class="stat-v">--</div></div>
        </div>
        <div class="row">
          <div class="stat-k" style="margin-bottom:4px">IP / Tên miền ESP32-CAM (tự cập nhật từ UART1 hoặc nhập tay):</div>
          <input id="camIpInp" class="inp" value="dogrobot.local" placeholder="vd: dogrobot.local hoặc 192.168.1.175">
        </div>
        <div class="grid">
          <button class="ok" onclick="camSnap()">Chụp 1 Ảnh Mới</button>
          <button class="ok" onclick="cmd('flash_on','Đã bật đèn Flash Camera')">Flash ON</button>
          <button class="sec" onclick="cmd('flash_off','Đã tắt đèn Flash Camera')">Flash OFF</button>
          <button class="sec" onclick="window.open('http://'+getCamIp(),'_blank')">Mở Web CAM ↗</button>
        </div>
        <div class="cam-wrap">
          <img id="camImg" alt="Bấm Chụp 1 Ảnh Mới hoặc Quét Tiền để xử lý ảnh...">
          <canvas id="camCvs" style="display:none"></canvas>
        </div>
      </div>

      <div class="card">
        <h3>Nhận Diện Tiền Việt Nam (1.000đ – 500.000đ)</h3>
        <div class="row">
          <div class="stat-k" style="margin-bottom:4px">URL Vision Server (tùy chọn):</div>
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

  <!-- TAB 5: ESP32 TAY CAM (TOI UU NGUOI MU) -->
  <div id="pane5" class="pane">
    <div class="legs">
      <div class="card">
        <h3>🎙️ GIỮ MIC ĐỂ NÓI &amp; NHẬN DIỆN KÝ TỰ</h3>
        <button id="sttStartBtn" class="b-go"
                style="width:100%;min-height:82px;font-size:1.3rem;font-weight:800;margin-bottom:10px;border:2px solid #facc15"
                onpointerdown="holdMicStart(event)" onpointerup="holdMicEnd(event)" onpointercancel="holdMicEnd(event)"
                aria-label="Giữ nút để nói lệnh Tiếng Việt điều khiển robot">🎙️ GIỮ ĐỂ NÓI (HOẶC GIỮ NÚT ĐEN 13)</button>
        <div id="sttTextBox" class="money-res"
             style="margin-top:0;margin-bottom:10px;text-align:center;font-size:1.38rem;font-weight:800;padding:14px;border-color:#38bdf8;color:#f8fafc;min-height:58px"
             role="status" aria-live="polite">Giữ nút và nói: đi tới, rẽ trái, ngồi, đứng, dừng...</div>
        <div class="stat-grid" style="margin-bottom:10px">
          <div class="stat-box"><div class="stat-k">Trạng thái Mic</div><div id="sttStatus" class="stat-v">Sẵn sàng</div></div>
          <div class="stat-box"><div class="stat-k">Lệnh 12 Servo</div><div id="sttServoCmd" class="stat-v">--</div></div>
        </div>
        <div class="stat-box" style="margin-bottom:10px">
          <div class="lbl" style="font-size:1rem"><span>🎤 Micro Tay cầm (<b id="hIpLbl">Chờ IP</b>)</span><b id="hMicState" style="color:#38bdf8">--</b></div>
          <div id="hMicVal" class="stat-v" style="font-size:1.15rem">RMS: 0/100</div>
          <div class="meter" style="height:18px;border:1px solid #475569"><div id="hMicBar" class="fill" style="background:#38bdf8"></div></div>
          <canvas id="hMicWave" height="68" style="width:100%;height:68px;display:block;margin-top:8px;background:#020617;border:1px solid #334155;border-radius:6px"></canvas>
          <div id="hWavStat" class="stat-k" style="margin-top:6px">Nhả Nút Đen (13) để nhận diện giọng nói &amp; chạy lệnh</div>
          <audio id="handleWavEl" controls style="width:100%;margin-top:6px;height:38px"></audio>
          <div style="margin-top:8px;padding-top:8px;border-top:1px solid #334155">
            <div class="stat-k" style="margin-bottom:4px">Nhận diện giọng nói Mic Tay cầm (INMP441):</div>
            <div style="display:flex;gap:6px;flex-wrap:wrap;margin-bottom:6px">
              <select id="sttEngine" onchange="saveSttConfig()" style="flex:1;min-width:170px;background:#0f172a;color:#f8fafc;border:1px solid #475569;border-radius:8px;padding:7px;font-size:.88rem">
                <option value="auto">Tự động (API Key / Server PC)</option>
                <option value="server">Server Python PC (Miễn phí)</option>
                <option value="gemini">Gemini API (gemini-2.5-flash)</option>
                <option value="groq">Groq Whisper (whisper-large-v3-turbo)</option>
                <option value="browser">Mic Trình duyệt (Chrome)</option>
              </select>
            </div>
            <div style="display:flex;gap:6px;flex-wrap:wrap">
              <input id="sttServerInp" type="text" placeholder="Server STT PC: http://192.168.1.x:8000" onchange="saveSttConfig()" style="flex:1;min-width:160px;background:#0f172a;color:#f8fafc;border:1px solid #475569;border-radius:8px;padding:7px;font-size:.85rem">
              <input id="sttApiKeyInp" type="password" placeholder="API Key (AIza... hoặc gsk_...)" onchange="saveSttConfig()" style="flex:1;min-width:160px;background:#0f172a;color:#f8fafc;border:1px solid #475569;border-radius:8px;padding:7px;font-size:.85rem">
            </div>
          </div>
        </div>
        <label style="display:flex;gap:8px;align-items:center;font-size:.95rem;margin-bottom:8px">
          <input type="checkbox" id="sttAutoServo" checked> Tự chạy 12 Servo khi nói đúng lệnh
        </label>
        <div style="display:flex;gap:8px;flex-wrap:wrap">
          <input id="sttManualInp" type="text" placeholder="Thử gõ: đi tới / rẽ trái / ngồi" aria-label="Nhập câu thử lệnh servo" style="flex:1;min-width:180px;background:#0f172a;color:#f8fafc;border:1px solid #475569;border-radius:8px;padding:10px;font-size:1rem">
          <button class="b-ctrl" style="flex:0 0 auto;min-height:46px;font-size:1rem" onclick="testManualVoiceCmd()">CHẠY</button>
        </div>
        <div id="sttHist" class="stat-k" style="margin-top:8px">Lịch sử: --</div>
      </div>

      <div class="card">
        <h3>5 NÚT TAY CẦM &amp; QUÉT TIỀN (CAM)</h3>
        <div class="grid" style="margin-bottom:10px">
          <div id="btnAInd" class="btn-ind" style="border-color:#64748b;font-size:1rem;padding:12px">Đen (13)<br>Giữ Mic</div>
          <div id="btnBInd" class="btn-ind" style="border-color:#eab308;font-size:1rem;padding:12px">Vàng (14)<br>Đổi Mode</div>
          <div id="btnCInd" class="btn-ind" style="border-color:#e2e8f0;cursor:pointer;font-size:1rem;padding:12px" onclick="scanMoneyCamChip()" aria-label="Quét tiền bằng camera">Trắng (16)<br>Quét tiền</div>
          <div id="btnDInd" class="btn-ind" style="border-color:#22c55e;font-size:1rem;padding:12px">Xanh (17)<br>Đứng</div>
          <div id="btnSosInd" class="btn-ind" style="border-color:#a855f7;font-size:1rem;padding:12px">Tím (33)<br>SOS</div>
        </div>
        <div id="handleMoneyRes" class="money-res" style="margin-top:0;margin-bottom:10px;font-size:1.25rem;padding:12px">Chờ quét tiền (Nút Trắng 16)</div>
        <button class="b-go" style="width:100%;min-height:60px;font-size:1.15rem;font-weight:800;margin-bottom:8px" onclick="scanMoneyCamChip()">💵 QUÉT TIỀN &amp; CHỤP CAM MỚI</button>
        <div style="background:#0f172a;border:1px solid #334155;border-radius:8px;padding:6px">
          <div class="lbl" style="margin-bottom:4px"><span id="hCamIpTxt" class="stat-k">CAM: --</span><button class="b-ctrl" style="padding:4px 10px" onclick="camSnap()">Chụp ảnh</button></div>
          <img id="handleCamImg" alt="Ảnh CAM quét tiền" style="width:100%;max-height:200px;object-fit:contain;border-radius:6px;background:#020617;display:block">
        </div>
      </div>

      <div class="card">
        <h3>12 SERVO THỰC &amp; JOYSTICK</h3>
        <div class="stat-grid" style="margin-bottom:10px">
          <div class="stat-box"><div class="stat-k">Link Tay cầm</div><div id="nowVal" class="stat-v">--</div></div>
          <div class="stat-box"><div class="stat-k">12 Servo (PCA9685)</div><div id="hServoLu" class="stat-v">--</div></div>
          <div class="stat-box"><div class="stat-k">Chế độ Servo</div><div id="hServoMode" class="stat-v">--</div></div>
          <div class="stat-box"><div class="stat-k">Pin &amp; Mode Tay cầm</div><div id="hModeVal" class="stat-v">--</div></div>
        </div>
        <div class="stat-grid" style="margin-bottom:8px">
          <div class="stat-box"><div class="stat-k">Joystick (X / Y)</div><div id="joyVal" class="stat-v">X: 0 | Y: 0</div></div>
          <div class="stat-box"><div class="stat-k">Tốc độ &amp; Nút SW</div><div id="joySwVal" class="stat-v">100% | Nhả</div></div>
        </div>
        <div class="row">
          <div class="lbl"><span>Trục X (Trái ↔ Phải)</span><b id="joyXLbl">0</b></div>
          <div class="meter"><div id="joyXBar" class="fill" style="width:50%;background:#38bdf8"></div></div>
        </div>
        <div class="row">
          <div class="lbl"><span>Trục Y (Lùi ↔ Tiến)</span><b id="joyYLbl">0</b></div>
          <div class="meter"><div id="joyYBar" class="fill" style="width:50%;background:#22c55e"></div></div>
        </div>
        <div class="btns" style="margin-top:8px">
          <button class="b-go" data-cmd="stand" style="min-height:54px;font-size:1.05rem" onclick="cmd('stand','Đứng')">Đứng</button>
          <button class="b-ctrl" data-cmd="walk" style="min-height:54px;font-size:1.05rem" onclick="cmd('walk','Đi thẳng')">Đi thẳng</button>
          <button class="b-ctrl" data-cmd="back" style="min-height:54px;font-size:1.05rem" onclick="cmd('back','Đi lùi')">Lùi</button>
          <button class="b-ctrl" data-cmd="left" style="min-height:54px;font-size:1.05rem" onclick="cmd('left','Rẽ trái')">Rẽ trái</button>
          <button class="b-ctrl" data-cmd="right" style="min-height:54px;font-size:1.05rem" onclick="cmd('right','Rẽ phải')">Rẽ phải</button>
          <button class="b-ctrl" data-cmd="crawl" style="min-height:54px;font-size:1.05rem" onclick="cmd('crawl','Đi chậm')">Đi chậm</button>
          <button class="b-ctrl" data-cmd="sleft" style="min-height:54px;font-size:1.05rem" onclick="cmd('sleft','Ngang trái')">Ngang trái</button>
          <button class="b-ctrl" data-cmd="sright" style="min-height:54px;font-size:1.05rem" onclick="cmd('sright','Ngang phải')">Ngang phải</button>
          <button class="b-ctrl" data-cmd="sit" style="min-height:54px;font-size:1.05rem" onclick="cmd('sit','Ngồi')">Ngồi</button>
          <button class="b-ctrl" data-cmd="lie" style="min-height:54px;font-size:1.05rem" onclick="cmd('lie','Nằm')">Nằm</button>
          <button class="b-ctrl" data-cmd="wave" style="min-height:54px;font-size:1.05rem" onclick="cmd('wave','Chào')">Chào</button>
          <button class="b-stop" data-cmd="stop" style="min-height:54px;font-size:1.05rem" onclick="cmd('stop','Dừng')">Dừng</button>
          <button class="warn" data-cmd="off" style="min-height:54px;font-size:1.05rem" onclick="cmd('off','Tắt PWM')">Tắt PWM</button>
        </div>
        <div class="grid" style="margin-top:8px">
          <button class="warn" data-sort="1" style="min-height:56px;font-size:1rem" onclick="cmd('sort_missing','Gạt lỗi Thiếu linh kiện')">⚠️ Lỗi Thiếu linh kiện (CH 12) · <span id="hSort12">0</span></button>
          <button class="stop" data-sort="2" style="min-height:56px;font-size:1rem" onclick="cmd('sort_misplaced','Gạt lỗi Sai vị trí')">🔄 Lỗi Sai vị trí (CH 13) · <span id="hSort13">0</span></button>
        </div>
        <div id="hServoLegs" class="stat-k" style="margin-top:8px">Góc 4 chân: --</div>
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
let g_voiceOn = localStorage.getItem('voiceOn') !== '0';
let g_lastSnap = null;
let g_lastAlertAt = 0;
let g_prevBtnA = false;
let g_lastAiSeq = -1;
let g_lastMoneySeq = -1;
let g_handleIp = '';

function showTab(n){
  curTab = n;
  const tabLabels = ['Điều khiển', 'Dáng đi và IK', 'Hiệu chuẩn Servo', 'ESP32 Chính', 'ESP32 Camera', 'ESP32 Tay cầm'];
  for(let i=0;i<6;i++){
    const t = document.getElementById('tab'+i);
    t.className = (i===n) ? 'tab active' : 'tab';
    t.setAttribute('aria-selected', i===n ? 'true' : 'false');
    document.getElementById('pane'+i).className = (i===n) ? 'pane active' : 'pane';
  }
  clearInterval(refreshTimer);
  refresh();
  refreshTimer = setInterval(refresh, n>=3 ? 350 : 1500);
  if(n === 4 && !document.getElementById('camImg').getAttribute('src')){
    camSnap();
  }
}
function toggleVoice(){}
function readFullStatus(){}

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
  if(note){
    setMsg(note);
    speakVN(note, true);
  }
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
    g_lastSnap = j;
    const isAuto = !!(j.auto && j.auto.on);
    const bAuto = document.getElementById('btnModeAuto'), bMan = document.getElementById('btnModeManual');
    if(bAuto && bMan){
      bAuto.className = isAuto ? 'ok active-mode' : 'sec';
      bMan.className = !isAuto ? 'ok active-mode' : 'sec';
    }
    let activeCmd = '';
    if(j.mode === 'WALK_FWD') activeCmd = 'walk';
    else if(j.mode === 'WALK_BACK') activeCmd = 'back';
    else if(j.mode === 'TURN_LEFT') activeCmd = 'left';
    else if(j.mode === 'TURN_RIGHT') activeCmd = 'right';
    else if(j.mode === 'STRAFE_LEFT') activeCmd = 'sleft';
    else if(j.mode === 'STRAFE_RIGHT') activeCmd = 'sright';
    else if(j.mode === 'CRAWL_FWD') activeCmd = 'crawl';
    else if(j.mode === 'OFF' || !j.enabled) activeCmd = 'off';
    else if(j.mode === 'POSE') activeCmd = (j.lastCmd && ['stand','sit','lie','wave','home','stop'].includes(j.lastCmd)) ? j.lastCmd : 'stand';
    document.querySelectorAll('button[data-cmd]').forEach(btn=>{
      btn.classList.toggle('cmd-on', btn.getAttribute('data-cmd') === activeCmd);
    });
    if(j.sort){
      const actM = j.sort.active || 0;
      document.querySelectorAll('button[data-sort="1"]').forEach(b=>b.classList.toggle('cmd-on', !!(actM & 1)));
      document.querySelectorAll('button[data-sort="2"]').forEach(b=>b.classList.toggle('cmd-on', !!(actM & 2)));
      const sm = document.getElementById('sortMissCnt'), sx = document.getElementById('sortMisCnt');
      if(sm) sm.innerText = `Đã gạt: ${j.sort.missCnt||0} (${j.sort.a12}°)` ;
      if(sx) sx.innerText = `Đã gạt: ${j.sort.misCnt||0} (${j.sort.a13}°)` ;
      const h12 = document.getElementById('hSort12'), h13 = document.getElementById('hSort13');
      if(h12) h12.innerText = `${j.sort.missCnt||0}`;
      if(h13) h13.innerText = `${j.sort.misCnt||0}`;
      const v12 = document.getElementById('v12'), r12 = document.getElementById('r12');
      const v13 = document.getElementById('v13'), r13 = document.getElementById('r13');
      if(v12 && r12 && document.activeElement !== r12){ v12.innerText = j.sort.a12 + '°'; r12.value = j.sort.a12; }
      if(v13 && r13 && document.activeElement !== r13){ v13.innerText = j.sort.a13 + '°'; r13.value = j.sort.a13; }
    }
    const imuTxt = (j.imu && j.imu.ok)
      ? (j.imu.fresh ? `MPU6050: R ${j.imu.roll.toFixed(1)}° P ${j.imu.pitch.toFixed(1)}°` : 'MPU6050: STALE/ERR')
      : 'MPU6050: OFF';
    const ussTxt = j.uss
      ? `USS: L ${j.uss.l<350?Math.round(j.uss.l)+'cm':'--'} R ${j.uss.r<350?Math.round(j.uss.r)+'cm':'--'}`
      : 'USS: --';
    const stEl = document.getElementById('status');
    if(stEl) stEl.innerText = `PCA9685: ${j.pca9685} | ${imuTxt} | ${ussTxt} | Mode: ${j.mode} | PWM: ${j.enabled?'ON':'OFF'}`;
    const hsl = document.getElementById('hServoLu'), hsm = document.getElementById('hServoMode'), hsle = document.getElementById('hServoLegs');
    if(hsl) hsl.innerText = `${j.pca9685} | PWM: ${j.enabled?'BẬT (ĐANG CHẠY)':'TẮT'}`;
    if(hsm){
      const jx = j.espnow ? (j.espnow.joyX||0) : 0, jy = j.espnow ? (j.espnow.joyY||0) : 0;
      let jDir = 'Đứng yên';
      if(jy > 30) jDir = 'Tay cầm: TIẾN'; else if(jy < -30) jDir = 'Tay cầm: LÙI';
      else if(jx < -35) jDir = 'Tay cầm: RẼ TRÁI'; else if(jx > 35) jDir = 'Tay cầm: RẼ PHẢI';
      hsm.innerText = `${j.mode} | ${jDir}`;
    }
    if(hsle && j.servos && j.servos.length >= 12){
      const sv = j.servos;
      hsle.innerText = `Góc 12 Servo thực -> FL:[${sv[0].angle},${sv[1].angle},${sv[2].angle}] | FR:[${sv[3].angle},${sv[4].angle},${sv[5].angle}] | RL:[${sv[6].angle},${sv[7].angle},${sv[8].angle}] | RR:[${sv[9].angle},${sv[10].angle},${sv[11].angle}]`;
    }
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
      const dl = j.uss.l, dr = j.uss.r, db = (j.uss.b !== undefined ? j.uss.b : 999);
      document.getElementById('ussLVal').innerText = dl<350 ? dl.toFixed(1)+' cm' : 'Thông (>3.5m)';
      document.getElementById('ussRVal').innerText = dr<350 ? dr.toFixed(1)+' cm' : 'Thông (>3.5m)';
      const bVal = document.getElementById('ussBVal'), bBar = document.getElementById('ussBBar');
      if(bVal) bVal.innerText = db<350 ? db.toFixed(1)+' cm' : 'Thông (>3.5m)';
      const pl = dl<350 ? Math.max(5, Math.min(100, 100 - dl/2.0)) : 5;
      const pr = dr<350 ? Math.max(5, Math.min(100, 100 - dr/2.0)) : 5;
      const pb = db<350 ? Math.max(5, Math.min(100, 100 - db/2.0)) : 5;
      const bl = document.getElementById('ussLBar'), br = document.getElementById('ussRBar');
      bl.style.width = pl+'%'; bl.style.background = dl<30 ? '#ef4444' : (dl<60 ? '#f59e0b' : '#22c55e');
      br.style.width = pr+'%'; br.style.background = dr<30 ? '#ef4444' : (dr<60 ? '#f59e0b' : '#22c55e');
      if(bBar){ bBar.style.width = pb+'%'; bBar.style.background = db<25 ? '#ef4444' : (db<50 ? '#f59e0b' : '#22c55e'); }
    }
    if(j.imu){
      document.getElementById('luState').innerText = `${j.pca9685} | PWM:${j.enabled?'ON':'OFF'}`;
      document.getElementById('imuVal').innerText = j.imu.ok ? `R ${j.imu.roll.toFixed(1)}° / P ${j.imu.pitch.toFixed(1)}°` : 'KHÔNG THẤY';
    }
    if(j.safety){
      document.getElementById('batVal').innerText = `Robot ${j.safety.bat}% (${j.safety.volts.toFixed(1)}V) | Tay ${j.espnow?j.espnow.hbat:0}%`;
      const cmTxt = (j.safety.radarOk && j.safety.radarCm > 0) ? ` (${j.safety.radarCm} cm)` : '';
      const radTxt = j.safety.radar ? ('CÓ NGƯỜI' + cmTxt + '!') : (j.safety.radarOk ? 'Trống (UART OK)' : 'Yên');
      const dropTxt = j.safety.pcf ? (j.safety.drop ? 'RƠI!' : 'An toàn') : 'Chưa PCF';
      document.getElementById('safVal').innerText = `Radar: ${radTxt} | ${dropTxt}`;
      document.getElementById('dfpState').innerText = j.safety.dfpOk ? `Sẵn sàng (${j.safety.dfpFiles} file MP3)` : 'Chờ kiểm tra / Không thẻ SD';
    }
    if(j.mail){
      document.getElementById('mailState').innerText = `${j.mail.status} (Đã gửi: ${j.mail.count})`;
    }
    if(j.money){
      if(g_lastMoneySeq < 0){ g_lastMoneySeq = j.money.seq; }
      else if(j.money.seq > g_lastMoneySeq){
        g_lastMoneySeq = j.money.seq;
        const dm = j.money.denom;
        const hBox = document.getElementById('handleMoneyRes');
        const mOut = document.getElementById('moneyOut');
        const ip = getCamIp();
        if(ip && ip !== '0.0.0.0'){ setCamPreviewSrc(`http://${ip}/last.jpg?t=${Date.now()}`); }
        if(dm && dm !== 'none'){
          const lbl = `${Number(dm).toLocaleString('vi-VN')} VNĐ`;
          if(hBox){ hBox.style.borderColor='#22c55e'; hBox.style.color='#34d399'; hBox.innerText='Kết quả quét (Nút Trắng 16): ' + lbl; }
          if(mOut){ mOut.style.borderColor='#22c55e'; mOut.style.color='#34d399'; mOut.innerText=lbl; }
          speakVN(`Tờ ${Number(dm).toLocaleString('vi-VN')} đồng`, true);
        } else {
          if(hBox){ hBox.style.borderColor='#f59e0b'; hBox.style.color='#fbbf24'; hBox.innerText='Chưa xác định mệnh giá'; }
          if(mOut){ mOut.style.borderColor='#f59e0b'; mOut.style.color='#fbbf24'; mOut.innerText='Chưa xác định mệnh giá'; }
          speakVN('Chưa xác định mệnh giá', true);
        }
      }
    }
    if(j.espnow){
      document.getElementById('nowVal').innerText = j.espnow.failsafe ? 'MẤT SÓNG >2.5s!' : (j.espnow.alive ? `KẾT NỐI TỐT (${j.espnow.ageMs}ms)` : (j.espnow.paired ? 'CHỜ TÍN HIỆU' : 'CHƯA GHÉP'));
      const modeName = (j.espnow.opMode === 1) ? 'ĐỨNG GÁC' : 'DẪN ĐƯỜNG';
      document.getElementById('hModeVal').innerText = `${modeName} | Pin ${j.espnow.hbat}%`;
      const jx = j.espnow.joyX || 0, jy = j.espnow.joyY || 0, sp = j.espnow.speed || 100, fl = j.espnow.flags || 0;
      document.getElementById('joyVal').innerText = `X: ${jx} | Y: ${jy}`;
      document.getElementById('joySwVal').innerText = `${sp}% | ${(fl&2)?'ĐANG NHẤN SW':'Nhả'}`;
      document.getElementById('joyXLbl').innerText = jx;
      document.getElementById('joyYLbl').innerText = jy;
      document.getElementById('joyXBar').style.width = Math.max(0, Math.min(100, (jx + 100) / 2)) + '%';
      document.getElementById('joyYBar').style.width = Math.max(0, Math.min(100, (jy + 100) / 2)) + '%';
      const curBtnA = !!(fl & 4);
      document.getElementById('btnAInd').className = curBtnA ? 'btn-ind on' : 'btn-ind';
      if(j.espnow.ip && j.espnow.ip !== '0.0.0.0'){
        g_handleIp = j.espnow.ip;
        const ipEl = document.getElementById('hIpLbl');
        if(ipEl) ipEl.innerText = g_handleIp;
      }
      if(curBtnA && !g_prevBtnA){ onPhysicalBtnAHoldStart(); }
      else if(!curBtnA && g_prevBtnA){ onPhysicalBtnARelease(); }
      g_prevBtnA = curBtnA;
      const curAiSeq = j.espnow.aiSeq || 0;
      if(g_lastAiSeq < 0){ g_lastAiSeq = curAiSeq; }
      else if(curAiSeq > g_lastAiSeq){ g_lastAiSeq = curAiSeq; pollHandleWavNow(6); }
      document.getElementById('btnBInd').className = (fl & 32) ? 'btn-ind on' : 'btn-ind';
      document.getElementById('btnCInd').className = (fl & 8) ? 'btn-ind on' : 'btn-ind';
      document.getElementById('btnDInd').className = (fl & 16) ? 'btn-ind on' : 'btn-ind';
      document.getElementById('btnSosInd').className = (fl & 1) ? 'btn-ind sos' : 'btn-ind';
      const mr = j.espnow.micRms || 0;
      g_lastMicRms = mr;
      document.getElementById('hMicState').innerText = j.espnow.alive ? (mr > 0 ? '🔴 ĐANG THU...' : 'CHỜ GIỮ NÚT') : 'CHỜ TAY CẦM';
      document.getElementById('hMicVal').innerText = `RMS: ${mr}/100`;
      document.getElementById('hMicBar').style.width = Math.min(100, mr) + '%';
      document.getElementById('hMicBar').style.background = mr > 0 ? '#22c55e' : '#334155';
    }
    if(j.gps){
      document.getElementById('gpsState').innerText = j.gps.fix ? 'ĐÃ BẮT VỆ TINH' : (j.gps.rx ? 'ĐANG NHẬN NMEA' : 'KHÔNG CÓ DỮ LIỆU');
      document.getElementById('gpsMeta').innerText = `${j.gps.sats} vệ tinh | ${j.gps.sentences||0} gói`;
      document.getElementById('gpsCoord').innerText = j.gps.fix ? `${j.gps.lat.toFixed(6)}, ${j.gps.lon.toFixed(6)}` : 'Chờ ngoài trời để Fix GPS...';
      const gm = document.getElementById('gpsMap');
      if(j.gps.fix){ gm.href = `https://maps.google.com/?q=${j.gps.lat},${j.gps.lon}`; gm.style.display='inline'; }
      else { gm.style.display='none'; }
    }
    if(j.vision){
      document.getElementById('camState').innerText = j.vision.ok ? `ONLINE (${j.vision.ip})` : 'OFFLINE (Chờ UART1 / Wi-Fi)';
      document.getElementById('camVis').innerText = j.vision.ok ? `H${j.vision.hazard} · ${j.vision.label} (${j.vision.action||'GO'})` : '--';
      const ipEl = document.getElementById('camIpInp');
      const hcTxt = document.getElementById('hCamIpTxt');
      if(hcTxt) hcTxt.innerText = j.vision.ok ? ('CAM: ' + j.vision.ip) : 'CAM: Chờ kết nối';
      if(j.vision.ok && j.vision.ip && j.vision.ip!=='0.0.0.0' && j.vision.ip!=='AP' && document.activeElement!==ipEl && !ipEl.dataset.edited){
        const changed = (ipEl.value !== j.vision.ip);
        ipEl.value = j.vision.ip;
        if(changed && (curTab === 4 || curTab === 5)){ camSnap(); }
      }
    }
  }catch(e){ console.error('refresh err:', e); }
}

function speakVN(txt, force=false){}
function getCamIp(){ return document.getElementById('camIpInp').value.trim(); }
let g_sttRec = null;
let g_sttListening = false;
let g_sttLatestText = '';
let g_sttHandledText = '';
let g_sttHistArr = [];
let g_wavPollTimer = null;
let g_lastTranscribedSeq = 0;
let g_lastMicRms = 0;
let g_waveHist = new Array(52).fill(2);
setInterval(()=>{
  const cvs = document.getElementById('hMicWave');
  if(!cvs || curTab !== 5) return;
  const w = cvs.clientWidth || 320, h = cvs.height || 68;
  if(cvs.width !== w) cvs.width = w;
  const jit = g_lastMicRms > 0 ? (Math.random() - 0.5) * Math.max(4, g_lastMicRms * 0.35) : 0;
  const v = g_lastMicRms > 0 ? Math.max(4, Math.min(100, g_lastMicRms + jit)) : 2;
  g_waveHist.push(v);
  if(g_waveHist.length > 52) g_waveHist.shift();
  const ctx = cvs.getContext('2d');
  ctx.clearRect(0, 0, w, h);
  ctx.strokeStyle = 'rgba(56,189,248,0.22)';
  ctx.beginPath(); ctx.moveTo(0, h/2); ctx.lineTo(w, h/2); ctx.stroke();
  const bw = w / g_waveHist.length;
  for(let i = 0; i < g_waveHist.length; ++i){
    const amp = (g_waveHist[i] / 100) * (h * 0.46);
    ctx.fillStyle = g_waveHist[i] > 38 ? '#22c55e' : '#38bdf8';
    ctx.fillRect(i * bw + 1, h/2 - amp, Math.max(2, bw - 2), Math.max(2, amp * 2));
  }
}, 90);
function setCamPreviewSrc(srcUrl){
  const c1 = document.getElementById('camImg');
  const c2 = document.getElementById('handleCamImg');
  if(c1) c1.src = srcUrl;
  if(c2) c2.src = srcUrl;
}
function saveSttConfig(){
  const eng = document.getElementById('sttEngine');
  const srv = document.getElementById('sttServerInp');
  const key = document.getElementById('sttApiKeyInp');
  if(eng) localStorage.setItem('sttEngine', eng.value);
  if(srv) localStorage.setItem('sttServer', srv.value.trim());
  if(key) localStorage.setItem('sttApiKey', key.value.trim());
}
function loadSttConfig(){
  const eng = document.getElementById('sttEngine');
  const srv = document.getElementById('sttServerInp');
  const key = document.getElementById('sttApiKeyInp');
  if(eng) eng.value = localStorage.getItem('sttEngine') || 'auto';
  let savedSrv = localStorage.getItem('sttServer') || '';
  if(!savedSrv || savedSrv === 'http://192.168.1.196:8000' || savedSrv === 'http://192.168.1.72:8000') savedSrv = 'http://192.168.110.164:8000';
  if(srv) srv.value = savedSrv;
  if(key) key.value = localStorage.getItem('sttApiKey') || '';
}
function blobToBase64(blob){
  return new Promise((resolve, reject)=>{
    const fr = new FileReader();
    fr.onload = ()=>{
      const res = String(fr.result || '');
      const idx = res.indexOf(',');
      resolve(idx >= 0 ? res.slice(idx + 1) : res);
    };
    fr.onerror = reject;
    fr.readAsDataURL(blob);
  });
}
async function transcribeHandleWav(blob, seq){
  const st = document.getElementById('sttStatus');
  const box = document.getElementById('sttTextBox');
  const eng = (document.getElementById('sttEngine')?.value || 'auto');
  const key = (document.getElementById('sttApiKeyInp')?.value || '').trim();
  const srv = (document.getElementById('sttServerInp')?.value || '').trim().replace(/\/$/,'');
  let mode = eng;
  if(mode === 'auto'){
    if(key.startsWith('gsk_')) mode = 'groq';
    else if(key.length > 15) mode = 'gemini';
    else if(srv) mode = 'server';
    else mode = 'none';
  }
  if(mode === 'browser' || mode === 'none'){
    if(st) st.innerText = 'Chưa cấu hình STT';
    if(box){
      box.style.borderColor = '#f59e0b';
      box.style.color = '#fde68a';
      box.innerText = 'Đã thu xong âm thanh! Hãy nhập URL Server Python PC hoặc dán Gemini/Groq API Key ở dưới để dịch thành chữ & chạy lệnh.';
    }
    return;
  }
  if(st) st.innerText = '⏳ Đang dịch giọng nói...';
  if(box){
    box.style.borderColor = '#38bdf8';
    box.style.color = '#bae6fd';
    box.innerText = '⏳ Đang chuyển giọng nói Mic Tay cầm thành chữ...';
  }
  try{
    let text = '';
    if(mode === 'server'){
      if(!srv) throw new Error('Chưa nhập URL Server Python PC');
      const r = await fetch(`${srv}/stt`, {method:'POST', headers:{'Content-Type':'audio/wav'}, body:blob});
      const j = await r.json();
      if(!r.ok || j.ok === false) throw new Error(j.error || ('HTTP ' + r.status));
      text = (j.text || '').trim();
    } else if(mode === 'groq'){
      if(!key) throw new Error('Chưa nhập Groq API Key');
      const fd = new FormData();
      fd.append('file', blob, 'audio.wav');
      fd.append('model', 'whisper-large-v3-turbo');
      fd.append('language', 'vi');
      const r = await fetch('https://api.groq.com/openai/v1/audio/transcriptions', {
        method:'POST',
        headers:{'Authorization': 'Bearer ' + key},
        body:fd
      });
      const j = await r.json();
      if(!r.ok) throw new Error((j.error && j.error.message) || ('HTTP ' + r.status));
      text = (j.text || '').trim();
    } else if(mode === 'gemini'){
      if(!key) throw new Error('Chưa nhập Gemini API Key');
      const b64 = await blobToBase64(blob);
      const url = `https://generativelanguage.googleapis.com/v1beta/models/gemini-flash-lite-latest:generateContent?key=${encodeURIComponent(key)}`;
      const body = {
        contents:[{
          parts:[
            {text:'Nghe đoạn ghi âm tiếng Việt sau và chỉ trả về đúng nguyên văn câu người dùng vừa nói (không giải thích, không thêm dấu ngoặc kép). Nếu không nghe rõ tiếng nói thì trả về rỗng.'},
            {inline_data:{mime_type:'audio/wav', data:b64}}
          ]
        }]
      };
      const r = await fetch(url, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)});
      const j = await r.json();
      if(!r.ok) throw new Error((j.error && j.error.message) || ('HTTP ' + r.status));
      text = (j.candidates && j.candidates[0] && j.candidates[0].content && j.candidates[0].content.parts)
        ? j.candidates[0].content.parts.map(p=>p.text||'').join(' ').trim() : '';
    }
    if(text){
      if(st) st.innerText = `✅ Xong (#${seq})`;
      handleRecognizedSentence(text, true);
    } else {
      if(st) st.innerText = 'Không nghe rõ';
      if(box){ box.style.borderColor='#f59e0b'; box.style.color='#fde68a'; box.innerText='Không nhận ra tiếng nói rõ ràng — thử nói to và gần mic hơn'; }
      notifyHandleVoice(false);
    }
  }catch(e){
    if(st) st.innerText = 'Lỗi STT';
    if(box){ box.style.borderColor='#ef4444'; box.style.color='#fca5a5'; box.innerText='Lỗi nhận diện: ' + e.message; }
  }
}
function resetMicIdleUi(){
  const st = document.getElementById('sttStatus');
  if(st && (st.innerText.includes('ĐANG THU') || st.innerText.includes('Đang lấy'))) st.innerText = 'Sẵn sàng';
  const hw = document.getElementById('hWavStat');
  if(hw && (hw.innerText.includes('Đang giữ') || hw.innerText.includes('Đang thu') || hw.innerText.includes('đang tải'))) {
    hw.innerText = 'Nhả Nút Đen (13) để nhận diện giọng nói & chạy lệnh';
  }
}
function pollHandleWavNow(retries=8){
  const st = document.getElementById('hWavStat');
  if(!g_handleIp || g_handleIp === '0.0.0.0'){ resetMicIdleUi(); return; }
  if(g_wavPollTimer) clearTimeout(g_wavPollTimer);
  g_wavPollTimer = setTimeout(async ()=>{
    try{
      const r = await fetch(`http://${g_handleIp}/status`, {mode:'cors'});
      const d = await r.json();
      if(d.ready && !d.recording && d.recSeq && d.recSeq !== g_lastTranscribedSeq){
        if(d.aiBusy){
          if(st) st.innerText = '⏳ Tay cầm đang gửi Gemini Online AI...';
          if(retries > 0) pollHandleWavNow(retries - 1);
          return;
        }
        g_lastTranscribedSeq = d.recSeq;
        if(st) st.innerText = `Đã thu ${(d.samples/16000).toFixed(2)}s (#${d.recSeq}) — Bấm Play để nghe lại`;
        const wr = await fetch(`http://${g_handleIp}/audio.wav?t=${Date.now()}`, {mode:'cors'});
        const blob = await wr.blob();
        const p = document.getElementById('handleWavEl');
        if(p){ p.src = URL.createObjectURL(blob); p.load(); }
        if(d.aiText && d.aiCmd && d.aiCmd !== 'none'){
          const box = document.getElementById('sttTextBox');
          const cmdEl = document.getElementById('sttServoCmd');
          const stEl = document.getElementById('sttStatus');
          if(stEl) stEl.innerText = `✅ Gemini Tay cầm (${d.aiMs||0}ms)`;
          if(box){ box.style.borderColor='#22c55e'; box.style.color='#f8fafc'; box.innerText='"'+d.aiText+'"'; }
          if(cmdEl) cmdEl.innerText = (d.aiLabel || d.aiCmd) + ' [TAY CẦM AI]';
        } else {
          transcribeHandleWav(blob, d.recSeq);
        }
      }else if(retries > 0){
        pollHandleWavNow(retries - 1);
      }else{
        resetMicIdleUi();
      }
    }catch(e){
      console.error('wav poll err:', e);
      resetMicIdleUi();
    }
  }, 180);
}
function holdMicStart(ev){
  if(ev && ev.preventDefault) ev.preventDefault();
  const eng = (document.getElementById('sttEngine')?.value || 'auto');
  const hasHandle = (g_handleIp && g_handleIp !== '0.0.0.0');
  if(hasHandle && eng !== 'browser'){
    fetch(`http://${g_handleIp}/rec`, {mode:'cors'}).catch(()=>{});
    const hw = document.getElementById('hWavStat');
    if(hw) hw.innerText = '🔴 Đang thu Mic Tay cầm (INMP441)...';
    const st = document.getElementById('sttStatus');
    if(st) st.innerText = '🔴 ĐANG THU MIC...';
    const b = document.getElementById('sttStartBtn');
    if(b){ b.innerText = '🔴 ĐANG THU — NHẢ RA ĐỂ NHẬN DIỆN'; b.className='b-stop'; }
  } else {
    startVoiceSTT();
  }
}
function holdMicEnd(ev){
  if(ev && ev.preventDefault) ev.preventDefault();
  const eng = (document.getElementById('sttEngine')?.value || 'auto');
  const hasHandle = (g_handleIp && g_handleIp !== '0.0.0.0');
  if(hasHandle && eng !== 'browser'){
    const b = document.getElementById('sttStartBtn');
    if(b){ b.innerText = '🎙️ GIỮ ĐỂ NÓI (HOẶC GIỮ NÚT ĐEN 13)'; b.className='b-go'; }
    const st = document.getElementById('sttStatus');
    if(st) st.innerText = '⏳ Đang lấy âm thanh...';
    const hw = document.getElementById('hWavStat');
    if(hw) hw.innerText = 'Đã nhả nút — đang tải âm thanh từ tay cầm...';
    fetch(`http://${g_handleIp}/rec_stop`, {mode:'cors'}).then(()=>pollHandleWavNow(8)).catch(()=>resetMicIdleUi());
  } else {
    stopVoiceSTT();
  }
}
function onPhysicalBtnAHoldStart(){
  const hw = document.getElementById('hWavStat');
  if(hw) hw.innerText = '🔴 Đang giữ Nút Đen (13) — Hãy nói vào Mic tay cầm...';
  const st = document.getElementById('sttStatus');
  if(st) st.innerText = '🔴 ĐANG THU MIC...';
  const eng = (document.getElementById('sttEngine')?.value || 'auto');
  if(eng === 'browser') startVoiceSTT();
}
function onPhysicalBtnARelease(){
  const eng = (document.getElementById('sttEngine')?.value || 'auto');
  if(eng === 'browser') stopVoiceSTT();
  const st = document.getElementById('sttStatus');
  if(st) st.innerText = '⏳ Đang lấy âm thanh...';
  const hw = document.getElementById('hWavStat');
  if(hw) hw.innerText = 'Đã nhả Nút Đen (13) — đang tải âm thanh...';
  pollHandleWavNow(8);
}
function saveSortCfg(){
  const idl = document.getElementById('sortIdleInp').value;
  const psh = document.getElementById('sortPushInp').value;
  fetch(`/sort?idle=${encodeURIComponent(idl)}&push=${encodeURIComponent(psh)}`).then(()=>refresh());
  setMsg(`Đã đặt góc phân loại: Nghỉ ${idl}° / Gạt ${psh}°`);
}
function mapVoiceToServo(rawText){
  const raw = (rawText || '').toLowerCase().trim();
  const t = raw.normalize('NFD').replace(/[\u0300-\u036f]/g,'').replace(/đ/g,'d');
  if(!raw) return null;
  if(t.includes('thieu linh kien') || t.includes('loi thieu') || t.includes('thieu')){
    return {type:'cmd', c:'sort_missing', label:'SORT_MISSING (Gạt lỗi Thiếu linh kiện CH 12)', tts:'Lỗi thiếu linh kiện'};
  }
  if(t.includes('sai vi tri') || t.includes('lech vi tri') || t.includes('sai linh kien') || t.includes('loi sai')){
    return {type:'cmd', c:'sort_misplaced', label:'SORT_MISPLACED (Gạt lỗi Sai vị trí CH 13)', tts:'Lỗi sai vị trí'};
  }
  if(t.includes('dat lai phan loai') || t.includes('reset loi')){
    return {type:'cmd', c:'sort_reset', label:'SORT_RESET (Thu 2 cần gạt phân loại)', tts:'Đã đặt lại'};
  }
  if(raw.includes('dừng') || raw.includes('đứng lại') || raw.includes('đứng yên') || t.includes('dung lai') || t.includes('dung yen') || t.includes('stop') || t.includes('ngung') || t.includes('thoi')){
    return {type:'cmd', c:'stop', label:'STOP (Dừng di chuyển)', tts:'Đã dừng'};
  }
  if(t.includes('tat servo') || t.includes('tat dong co') || t.includes('ngat servo') || t.includes('ngat dien') || t.includes('tat di') || t === 'tat'){
    return {type:'cmd', c:'off', label:'OFF (Ngắt PWM 12 servo)', tts:'Đã tắt servo'};
  }
  if(t.includes('bat servo') || t.includes('bat dong co') || t.includes('khoi dong') || t.includes('mo servo') || t.includes('bat len')){
    return {type:'cmd', c:'stand', label:'STAND (Bật & Đứng dậy)', tts:'Đã bật servo'};
  }
  if(t.includes('ngang trai') || t.includes('dich trai') || t.includes('ne trai')) return {type:'cmd', c:'sleft', label:'STRAFE_LEFT (Đi ngang trái)', tts:'Đi ngang trái'};
  if(t.includes('ngang phai') || t.includes('dich phai') || t.includes('ne phai')) return {type:'cmd', c:'sright', label:'STRAFE_RIGHT (Đi ngang phải)', tts:'Đi ngang phải'};
  if(t.includes('re trai') || t.includes('quay trai') || t.includes('queo trai') || t.includes('sang trai') || t.includes('ben trai') || t.includes('trai')) return {type:'cmd', c:'left', label:'TURN_LEFT (Rẽ trái)', tts:'Rẽ trái'};
  if(t.includes('re phai') || t.includes('quay phai') || t.includes('queo phai') || t.includes('sang phai') || t.includes('ben phai') || t.includes('phai')) return {type:'cmd', c:'right', label:'TURN_RIGHT (Rẽ phải)', tts:'Rẽ phải'};
  if(t.includes('di cham') || t.includes('bo toi') || t === 'bo' || t.includes('cham')) return {type:'cmd', c:'crawl', label:'CRAWL_FWD (Đi chậm 3 chân)', tts:'Đi chậm'};
  if(t.includes('di lui') || t.includes('lui') || t.includes('back')) return {type:'cmd', c:'back', label:'WALK_BACK (Đi lùi)', tts:'Đi lùi'};
  if(t.includes('di toi') || t.includes('di thang') || t.includes('tien') || t.includes('di len') || t.includes('buoc') || t.includes('di bo') || t.includes('chay') || t.includes('walk') || t === 'di') return {type:'cmd', c:'walk', label:'WALK_FWD (Đi thẳng / Đi tới)', tts:'Đi tới'};
  if(t.includes('ngoi') || t.includes('sit')) return {type:'cmd', c:'sit', label:'POSE_SIT (Tư thế ngồi)', tts:'Ngồi xuống'};
  if(t.includes('nam') || t.includes('lie')) return {type:'cmd', c:'lie', label:'POSE_LIE (Tư thế nằm)', tts:'Nằm xuống'};
  if(raw.includes('đứng') || t.includes('dung day') || t.includes('dung len') || t.includes('stand')) return {type:'cmd', c:'stand', label:'POSE_STAND (Tư thế đứng)', tts:'Đứng lên'};
  if(t.includes('chao') || t.includes('vay') || t.includes('bat tay') || t.includes('gio chan') || t.includes('wave')) return {type:'cmd', c:'wave', label:'POSE_WAVE (Giơ chân chào)', tts:'Chào bạn'};
  if(t.includes('ve giua') || t.includes('giua') || t.includes('home')) return {type:'cmd', c:'home', label:'HOME (12 servo về 90 độ)', tts:'Về góc giữa'};
  if(t.includes('tu dong') || t.includes('dan duong')) return {type:'cmd', c:'mode_auto', label:'GUIDE_AUTO (Chế độ tự động)', tts:'Chế độ tự động'};
  if(t.includes('thu cong') || t.includes('dung gac')) return {type:'cmd', c:'mode_manual', label:'MANUAL (Chế độ thủ công)', tts:'Chế độ thủ công'};
  if(t.includes('quet tien') || t.includes('menh gia') || t.includes('doc tien') || t.includes('tien')) return {type:'money', c:'money', label:'SCAN_MONEY (Quét mệnh giá tiền)', tts:'Đang quét tiền'};
  return null;
}
function notifyHandleVoice(ok){
  if(!g_handleIp || g_handleIp === '0.0.0.0') return;
  if(ok){
    fetch(`http://${g_handleIp}/haptic?vib=100&buz=80`, {mode:'cors'}).catch(()=>{});
    setTimeout(()=>{ fetch(`http://${g_handleIp}/haptic?vib=0&buz=80`, {mode:'cors'}).catch(()=>{}); }, 170);
  } else {
    fetch(`http://${g_handleIp}/haptic?vib=0&buz=320`, {mode:'cors'}).catch(()=>{});
  }
}
function handleRecognizedSentence(rawText, isFinal){
  const box = document.getElementById('sttTextBox');
  const cmdEl = document.getElementById('sttServoCmd');
  if(!box || !cmdEl) return;
  g_sttLatestText = rawText;
  box.style.borderColor = isFinal ? '#22c55e' : '#38bdf8';
  box.style.color = '#f8fafc';
  box.innerText = (isFinal ? '"' + rawText + '"' : 'Đang nghe: "' + rawText + '"');
  if(!isFinal) return;
  g_sttHandledText = rawText;
  const act = mapVoiceToServo(rawText);
  const autoRun = document.getElementById('sttAutoServo')?.checked;
  g_sttHistArr.unshift(`[${new Date().toLocaleTimeString()}] "${rawText}" -> ${act ? act.label : 'Không khớp'}`);
  if(g_sttHistArr.length > 4) g_sttHistArr.pop();
  const hEl = document.getElementById('sttHist');
  if(hEl) hEl.innerHTML = g_sttHistArr.join('<br>');
  if(!act){
    cmdEl.innerText = 'Chưa khớp từ khóa';
    notifyHandleVoice(false);
    return;
  }
  if(autoRun){
    cmdEl.innerText = act.label + ' [ĐÃ CHẠY]';
    if(act.type === 'money'){ scanMoneyCamChip(); notifyHandleVoice(true); }
    else { cmd(act.c).then(()=>notifyHandleVoice(true)); }
  } else {
    cmdEl.innerText = act.label;
    notifyHandleVoice(true);
  }
}
function testManualVoiceCmd(){
  const inp = document.getElementById('sttManualInp');
  if(!inp) return;
  const txt = inp.value.trim();
  if(!txt) return;
  handleRecognizedSentence(txt, true);
}
function startVoiceSTT(){
  const SR = window.SpeechRecognition || window.webkitSpeechRecognition;
  const st = document.getElementById('sttStatus');
  if(!SR){
    if(st) st.innerText = 'Hãy mở bằng Chrome/Edge';
    return;
  }
  if(g_sttListening && g_sttRec){ return; }
  g_sttLatestText = '';
  g_sttHandledText = '';
  try{
    g_sttRec = new SR();
    g_sttRec.lang = 'vi-VN';
    g_sttRec.continuous = true;
    g_sttRec.interimResults = true;
    g_sttRec.onstart = ()=>{
      g_sttListening = true;
      if(st) st.innerText = '🔴 ĐANG NGHE...';
      const b = document.getElementById('sttStartBtn');
      if(b){ b.innerText = '🔴 ĐANG NGHE — NHẢ RA ĐỂ XỬ LÝ'; b.className='b-stop'; }
    };
    g_sttRec.onresult = (ev)=>{
      let txt = '';
      let isFin = false;
      for(let i = 0; i < ev.results.length; ++i){
        txt += ev.results[i][0].transcript + ' ';
        if(ev.results[i].isFinal) isFin = true;
      }
      txt = txt.trim();
      if(txt) handleRecognizedSentence(txt, isFin);
    };
    g_sttRec.onerror = (ev)=>{
      g_sttListening = false;
      const b = document.getElementById('sttStartBtn');
      if(b){ b.innerText = '🎙️ GIỮ ĐỂ NÓI (HOẶC GIỮ NÚT ĐEN 13)'; b.className='b-go'; }
      const box = document.getElementById('sttTextBox');
      if(ev.error === 'not-allowed' || ev.error === 'service-not-allowed'){
        if(st) st.innerText = 'CHẶN MIC';
        if(box){ box.style.borderColor='#ef4444'; box.style.color='#fca5a5'; box.innerText='Bấm giữ nút 🎙️ trên màn hình 1 lần để cấp quyền Mic Chrome'; }
      } else if(ev.error !== 'aborted' && ev.error !== 'no-speech'){
        if(st) st.innerText = 'Lỗi: ' + ev.error;
      }
    };
    g_sttRec.onend = ()=>{
      g_sttListening = false;
      const b = document.getElementById('sttStartBtn');
      if(b){ b.innerText = '🎙️ GIỮ ĐỂ NÓI (HOẶC GIỮ NÚT ĐEN 13)'; b.className='b-go'; }
      if(g_sttLatestText && g_sttLatestText !== g_sttHandledText){
        handleRecognizedSentence(g_sttLatestText, true);
      }
      if(st && st.innerText.includes('ĐANG NGHE')) st.innerText = 'Xong';
    };
    g_sttRec.start();
  }catch(e){
    g_sttListening = false;
    if(st) st.innerText = 'Lỗi STT: ' + e.message;
  }
}
function stopVoiceSTT(){
  g_sttListening = false;
  try{ if(g_sttRec) g_sttRec.stop(); }catch(e){}
  const st = document.getElementById('sttStatus');
  const b = document.getElementById('sttStartBtn');
  if(st) st.innerText = 'Đang xử lý...';
  if(b){ b.innerText = '🎙️ GIỮ ĐỂ NÓI (HOẶC GIỮ NÚT ĐEN 13)'; b.className='b-go'; }
}
function toggleVoiceSTT(){
  if(g_sttListening) stopVoiceSTT();
  else startVoiceSTT();
}
if(location.hostname === '192.168.4.1'){ document.getElementById('camIpInp').value = '192.168.4.2'; }
function camSnap(){
  const ip = getCamIp();
  if(!ip) return;
  setCamPreviewSrc(`http://${ip}/capture?t=${Date.now()}`);
}
async function fetchCamBlob(){
  const ip = getCamIp();
  const r = await fetch(`http://${ip}/capture?t=${Date.now()}`, {mode:'cors', cache:'no-store'});
  if(!r.ok) throw new Error('Không lấy được ảnh từ ESP32-CAM ('+ip+')');
  return await r.blob();
}
async function scanMoneyCamChip(){
  const out = document.getElementById('moneyOut');
  const sub = document.getElementById('moneySub');
  const hBox = document.getElementById('handleMoneyRes');
  const ip = getCamIp();
  if(!ip){
    if(out) out.innerText='Chưa có IP ESP32-CAM!';
    if(hBox) hBox.innerText='Chưa có IP ESP32-CAM!';
    return;
  }
  try{
    if(out) out.innerText = 'Đang chụp ảnh & xử lý AI trên ESP32-CAM...';
    if(hBox){ hBox.style.borderColor='#38bdf8'; hBox.style.color='#e2e8f0'; hBox.innerText = 'Đang chụp ảnh & quét tiền...'; }
    const resp = await fetch(`http://${ip}/money?t=${Date.now()}`, {mode:'cors', cache:'no-store'});
    if(!resp.ok) throw new Error('HTTP '+resp.status);
    const d = await resp.json();
    setCamPreviewSrc(`http://${ip}/last.jpg?t=${Date.now()}`);
    if(d.ok){
      const lbl = `${Number(d.denom).toLocaleString('vi-VN')} VNĐ (${Math.round((d.confidence||0)*100)}%)`;
      if(out){ out.style.borderColor='#22c55e'; out.style.color='#34d399'; out.innerText = lbl; }
      if(sub){ sub.innerText = `Tờ ${d.tts_vi} · Nguồn: ${d.source} (EI:${d.ei_label||'--'}@${Math.round((d.ei_conf||0)*100)}%) · ${d.infer_ms} ms`; }
      if(hBox){ hBox.style.borderColor='#22c55e'; hBox.style.color='#34d399'; hBox.innerText = 'Kết quả quét: ' + lbl; }
      speakVN(`Tờ ${d.tts_vi}`, true);
    }else{
      if(out){ out.style.borderColor='#f59e0b'; out.style.color='#fbbf24'; out.innerText = 'Chưa xác định mệnh giá'; }
      if(sub){ sub.innerText = `On-Chip (${d.infer_ms} ms) — Giữ tiền phẳng, đủ sáng hoặc bật Flash`; }
      if(hBox){ hBox.style.borderColor='#f59e0b'; hBox.style.color='#fbbf24'; hBox.innerText = 'Chưa xác định mệnh giá'; }
      speakVN('Chưa xác định mệnh giá', true);
    }
  }catch(e){
    if(out){ out.style.borderColor='#ef4444'; out.style.color='#f87171'; out.innerText = 'Chưa xác định mệnh giá'; sub.innerText = e.message; }
    if(hBox){ hBox.style.borderColor='#ef4444'; hBox.style.color='#f87171'; hBox.innerText = 'Chưa xác định mệnh giá (Lỗi kết nối CAM)'; }
    speakVN('Chưa xác định mệnh giá', true);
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
    setCamPreviewSrc(URL.createObjectURL(blob));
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
    setCamPreviewSrc(url);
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
loadSttConfig();
document.addEventListener('keydown', e=>{
  if(e.target && (e.target.tagName==='INPUT' || e.target.tagName==='TEXTAREA')) return;
  if(e.code==='Space'){ e.preventDefault(); cmd('stop','Đã dừng khẩn cấp'); }
  else if(e.key==='1'||e.key==='2'||e.key==='3'||e.key==='4'||e.key==='5'||e.key==='6'){ showTab(Number(e.key)-1); }
  else if(e.key==='a'||e.key==='A'){ cmd('mode_auto','Đã bật chế độ tự động'); }
  else if(e.key==='m'||e.key==='M'){ cmd('mode_manual','Đã chuyển sang chế độ thủ công'); }
  else if(e.code==='ArrowUp'){ e.preventDefault(); cmd('walk','Đi tới'); }
  else if(e.code==='ArrowDown'){ e.preventDefault(); cmd('back','Đi lùi'); }
  else if(e.code==='ArrowLeft'){ e.preventDefault(); cmd('left','Rẽ trái'); }
  else if(e.code==='ArrowRight'){ e.preventDefault(); cmd('right','Rẽ phải'); }
});

buildUI();
refresh();
refreshTimer = setInterval(refresh, 1500);
</script>
</body>
</html>
)rawliteral";

WebController::WebController(Quadruped &dog, PCA9685Driver &driver, MPU6050IMU &imu,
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
  const char *candSsid[2] = {staSsid, ALT_WIFI_SSID};
  const char *candPass[2] = {staPass ? staPass : "", ALT_WIFI_PASS};
  int chosen = -1;
  int32_t bestRssi = -999;
  int nScan = WiFi.scanNetworks(false, false, false, 180);
  for (int i = 0; i < nScan; ++i) {
    String s = WiFi.SSID(i);
    for (int j = 0; j < 2; ++j) {
      if (candSsid[j] && candSsid[j][0] != '\0' && s == candSsid[j] && WiFi.RSSI(i) > bestRssi) {
        bestRssi = WiFi.RSSI(i);
        chosen = j;
      }
    }
  }
  WiFi.scanDelete();
  if (chosen < 0 && staSsid && staSsid[0] != '\0') chosen = 0;

  if (chosen >= 0) {
    Serial.printf("[WiFi] Connecting to %s...\n", candSsid[chosen]);
    WiFi.begin(candSsid[chosen], candPass[chosen]);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 6500) {
      delay(200);
    }
    if (WiFi.status() == WL_CONNECTED) {
      apCh = static_cast<int>(WiFi.channel());
      Serial.printf("[WiFi] Connected to %s! IP: %s (ch=%d)\n",
                    candSsid[chosen], WiFi.localIP().toString().c_str(), apCh);
      if (MDNS.begin("robotdog")) {
        MDNS.addService("http", "tcp", 80);
        Serial.println(F("[mDNS] http://robotdog.local ready"));
      }
    } else {
      WiFi.disconnect(false);
      Serial.printf("[WiFi] %s not reachable -> using AP mode (ch=%d)\n", candSsid[chosen], apCh);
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
  _server.on("/sort", HTTP_GET, [this]() { handleSort(); });
  _server.begin();
}

void WebController::triggerSortServo(uint8_t idx, uint16_t holdMs) {
  if (idx > 1) return;
  uint8_t ch = (idx == 0) ? 12 : 13;
  _driver.setAngle(ch, _sortPushAngle);
  if (idx == 0) {
    _sortMissingAngle = _sortPushAngle;
    _sortMissingCnt++;
    _sortActiveMask |= 0x01;
  } else {
    _sortMisplacedAngle = _sortPushAngle;
    _sortMisplacedCnt++;
    _sortActiveMask |= 0x02;
  }
  _sortReturnAt[idx] = millis() + holdMs;
  Serial.printf("[SORT CH%u] Push -> %u deg (hold %u ms)\n", ch, _sortPushAngle, holdMs);
}

void WebController::updateSortServos() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < 2; ++i) {
    if (_sortReturnAt[i] != 0 && static_cast<int32_t>(now - _sortReturnAt[i]) >= 0) {
      _sortReturnAt[i] = 0;
      uint8_t ch = (i == 0) ? 12 : 13;
      _driver.setAngle(ch, _sortIdleAngle);
      if (i == 0) {
        _sortMissingAngle = _sortIdleAngle;
        _sortActiveMask &= ~0x01;
      } else {
        _sortMisplacedAngle = _sortIdleAngle;
        _sortActiveMask &= ~0x02;
      }
      Serial.printf("[SORT CH%u] Return -> %u deg\n", ch, _sortIdleAngle);
    }
  }
}

void WebController::handleSort() {
  touchActivity();
  if (_server.hasArg("idle")) {
    _sortIdleAngle = static_cast<uint8_t>(constrain(_server.arg("idle").toInt(), 0, 180));
    if (!(_sortActiveMask & 0x01)) { _sortMissingAngle = _sortIdleAngle; _driver.setAngle(12, _sortIdleAngle); }
    if (!(_sortActiveMask & 0x02)) { _sortMisplacedAngle = _sortIdleAngle; _driver.setAngle(13, _sortIdleAngle); }
  }
  if (_server.hasArg("push")) {
    _sortPushAngle = static_cast<uint8_t>(constrain(_server.arg("push").toInt(), 0, 180));
  }
  uint16_t holdMs = _server.hasArg("hold") ? static_cast<uint16_t>(constrain(_server.arg("hold").toInt(), 150, 5000)) : 800;
  if (_server.hasArg("type")) {
    String tp = _server.arg("type");
    if (tp == "missing" || tp == "1" || tp == "thieu") triggerSortServo(0, holdMs);
    else if (tp == "misplaced" || tp == "2" || tp == "sai") triggerSortServo(1, holdMs);
    else if (tp == "reset") {
      _sortMissingCnt = 0; _sortMisplacedCnt = 0;
      _sortReturnAt[0] = 0; _sortReturnAt[1] = 0; _sortActiveMask = 0;
      _driver.setAngle(12, _sortIdleAngle); _driver.setAngle(13, _sortIdleAngle);
      _sortMissingAngle = _sortIdleAngle; _sortMisplacedAngle = _sortIdleAngle;
    }
  }
  String json = "{\"ok\":true,\"a12\":" + String(_sortMissingAngle) +
                ",\"a13\":" + String(_sortMisplacedAngle) +
                ",\"missCnt\":" + String(_sortMissingCnt) +
                ",\"misCnt\":" + String(_sortMisplacedCnt) + "}";
  _server.send(200, "application/json", json);
}

void WebController::handleClient() {
  _server.handleClient();
  updateSortServos();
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
  String pca = "DISCONNECTED";
  if (_driver.isConnected()) {
    char buf[24];
    snprintf(buf, sizeof(buf), "I2C 0x%02X", _driver.getAddress());
    pca = buf;
  } else if (_driver.hasCommError()) {
    pca = "I2C ERR";
  }

  String json = "{";
  json += "\"pca9685\":\"" + pca + "\",";
  json += "\"mode\":\"" + String(_dog.getModeName()) + "\",";
  json += "\"lastCmd\":\"" + _lastCmd + "\",";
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
          ",\"r\":" + String(_uss.getRightCm(), 1) +
          ",\"b\":" + String(_uss.getRearCm(), 1) + "},";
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
            ",\"radarOk\":" + String(_telem->radarUartOk ? "true" : "false") +
            ",\"radarState\":" + String(_telem->radarState) +
            ",\"radarCm\":" + String(_telem->radarDistCm) +
            ",\"dfpOk\":" + String(_telem->dfpOk ? "true" : "false") +
            ",\"dfpFiles\":" + String(_telem->dfpFiles) +
            ",\"bat\":" + String(_telem->batPct) +
            ",\"volts\":" + String(_telem->batVolts, 2) + "},";
            json += "\"espnow\":{\"paired\":" + String(_telem->espNowPaired ? "true" : "false") +
            ",\"alive\":" + String(_telem->espNowAlive ? "true" : "false") +
            ",\"failsafe\":" + String(_telem->failsafe ? "true" : "false") +
            ",\"hbat\":" + String(_telem->handleBatPct) +
            ",\"opMode\":" + String(_telem->opMode) +
            ",\"joyX\":" + String(_telem->handleJoyX) +
            ",\"joyY\":" + String(_telem->handleJoyY) +
            ",\"speed\":" + String(_telem->handleSpeed) +
            ",\"flags\":" + String(_telem->handleFlags) +
            ",\"micRms\":" + String(_telem->handleMicRms) +
            ",\"aiSeq\":" + String(_telem->handleAiSeq) +
            ",\"ip\":\"" + _telem->handleIp + "\"" +
            ",\"ageMs\":" + String(_telem->handleAgeMs) + "},";
  }
  if (_email) {
    String ms = _email->getLastStatus();
    ms.replace("\"", "'");
    json += "\"mail\":{\"count\":" + String(_email->getSentCount()) +
            ",\"sending\":" + String(_email->isSending() ? "true" : "false") +
            ",\"status\":\"" + ms + "\"},";
  }
  if (_telem) {
    json += "\"money\":{\"seq\":" + String(_telem->moneySeq) +
            ",\"denom\":\"" + _telem->moneyDenom + "\"},";
  }
  json += "\"sort\":{\"a12\":" + String(_sortMissingAngle) +
          ",\"a13\":" + String(_sortMisplacedAngle) +
          ",\"idle\":" + String(_sortIdleAngle) +
          ",\"push\":" + String(_sortPushAngle) +
          ",\"missCnt\":" + String(_sortMissingCnt) +
          ",\"misCnt\":" + String(_sortMisplacedCnt) +
          ",\"active\":" + String(_sortActiveMask) + "},";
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
  String err;
  if (!executeCommand(_server.arg("c"), &err)) {
    _server.send(err.length() ? 503 : 400, "text/plain", err.length() ? err : String("Unknown command"));
    return;
  }
  _server.send(200, "text/plain", "OK");
}

bool WebController::executeCommand(const String &c, String *errMsg) {
  touchActivity();
  if (c == "home" || c == "stand" || c == "sit" || c == "lie" || c == "wave" ||
      c == "walk" || c == "crawl" || c == "back" || c == "left" || c == "right" ||
      c == "sleft" || c == "sright" || c == "stop" || c == "off") {
    _lastCmd = c;
  }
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
  } else if (c == "walk" || c == "crawl" || c == "back" || c == "left" || c == "right" || c == "sleft" || c == "sright") {
    _autoAvoid.setEnabled(false);
    _watchdogArmed = true;
    if (!_dog.isEnabled()) {
      _dog.moveToStand();
    }
    if (c == "walk") _dog.setMode(RobotMode::WALK_FWD);
    else if (c == "crawl") _dog.setMode(RobotMode::CRAWL_FWD);
    else if (c == "back") _dog.setMode(RobotMode::WALK_BACK);
    else if (c == "left") _dog.setMode(RobotMode::TURN_LEFT);
    else if (c == "right") _dog.setMode(RobotMode::TURN_RIGHT);
    else if (c == "sleft") _dog.setMode(RobotMode::STRAFE_LEFT);
    else if (c == "sright") _dog.setMode(RobotMode::STRAFE_RIGHT);
  } else if (c == "mode_auto" || c == "auto") {
    bool nextEn = (c == "mode_auto") ? true : !_autoAvoid.isEnabled();
    _watchdogArmed = false;
    _autoAvoid.setEnabled(nextEn);
    if (!nextEn) {
      _dog.setMode(RobotMode::POSE);
    }
  } else if (c == "mode_manual") {
    _watchdogArmed = false;
    _autoAvoid.setEnabled(false);
    if (!_dog.isEnabled()) {
      _dog.moveToStand();
    } else {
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
      if (errMsg) *errMsg = "IMU not connected";
      return false;
    }
  } else if (c == "balance") {
    if (!_dog.isBalanceEnabled() && !_imu.isDataFresh(200)) {
      if (errMsg) *errMsg = "IMU stale or disconnected";
      return false;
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
  } else if (c == "dfp1") {
    if (_safety) _safety->playVoiceTrack(1, 300);
  } else if (c == "dfp2") {
    if (_safety) _safety->playVoiceTrack(2, 300);
  } else if (c == "vol22") {
    if (_safety) { _safety->ensureDfpInit(); _safety->setVoiceVolume(22); }
  } else if (c == "vol28") {
    if (_safety) { _safety->ensureDfpInit(); _safety->setVoiceVolume(28); }
  } else if (c == "vol30") {
    if (_safety) { _safety->ensureDfpInit(); _safety->setVoiceVolume(30); }
  } else if (c == "sort_missing") {
    triggerSortServo(0, 800);
  } else if (c == "sort_misplaced") {
    triggerSortServo(1, 800);
  } else if (c == "sort_reset") {
    _sortMissingCnt = 0; _sortMisplacedCnt = 0;
    _sortReturnAt[0] = 0; _sortReturnAt[1] = 0; _sortActiveMask = 0;
    _driver.setAngle(12, _sortIdleAngle);
    _driver.setAngle(13, _sortIdleAngle);
    _sortMissingAngle = _sortIdleAngle;
    _sortMisplacedAngle = _sortIdleAngle;
  } else if (c == "mailtest") {
    if (_email && _telem) {
      _email->triggerStatusEmail("TEST", "Kiem tra ket noi Gmail Robot Dog",
                                 _uss.getLeftCm(), _uss.getRightCm(), _telem->radarDistCm,
                                 _telem->batPct, _telem->batVolts,
                                 _telem->gpsFix, _telem->gpsLat, _telem->gpsLon, _telem->gpsSats, _telem->gpsSentences,
                                 _telem->espNowAlive, _telem->camIp, 0);
    }
  } else {
    return false;
  }
  return true;
}

void WebController::handleServo() {
  touchActivity();
  if (!_server.hasArg("ch") || !_server.hasArg("a")) {
    _server.send(400, "text/plain", "Missing ch/a");
    return;
  }
  int ch = _server.arg("ch").toInt();
  int a = _server.arg("a").toInt();
  if (ch < 0 || a < 0 || a > 180 || (ch >= NUM_SERVOS && ch != 12 && ch != 13)) {
    _server.send(400, "text/plain", "Invalid ch or angle");
    return;
  }
  if (ch == 12 || ch == 13) {
    bool ok = _driver.setAngle(static_cast<uint8_t>(ch), static_cast<uint8_t>(a));
    if (ch == 12) _sortMissingAngle = static_cast<uint8_t>(a);
    else _sortMisplacedAngle = static_cast<uint8_t>(a);
    _server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "PCA9685 write failed");
    return;
  }
  _autoAvoid.setEnabled(false);
  _watchdogArmed = false;
  bool ok = _dog.setRawServo(static_cast<uint8_t>(ch), static_cast<uint8_t>(a));
  _server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "PCA9685 write failed");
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
