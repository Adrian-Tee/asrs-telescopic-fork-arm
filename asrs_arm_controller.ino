
// ============================================================
// Telescopic Fork — Rack & Pinion Controller + ESP32 Web UI
// Board    : ESP32
// Driver   : A4988
// Motor    : NEMA 17HS4401
//
// Coordinate System (from MSD2 Assignment V3):
//   X = Tower horizontal travel  (0.5m–2.5m, sent via ESP-NOW to Tower)
//   Y = Telescopic fork arm      (±300mm, controlled by THIS ESP32)
//   Z = Tower vertical travel    (0.4m–1.6m, sent via ESP-NOW to Tower)
// ============================================================

#include <AccelStepper.h>
#include <esp_now.h>
#include <WiFi.h>
#include <DNSServer.h>
#include <WebServer.h>
#include <ASRSCommunication.h>   // ARM <-> Tower link (ESP-NOW primary, UART backup)

// ─────────────────────────────────────────────────────────────
// WIFI SERVER
// ─────────────────────────────────────────────────────────────
WebServer server(80);
DNSServer dnsServer;

const char* ssid     = "ASRS_ARM";
const char* password = "CHANGE_ME";   // set your own (min 8 characters)
const uint8_t ESP_NOW_CHANNEL = 1;
const uint8_t RACK_MAC[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00}  /* replace with your rack ESP32 MAC */;

// ─────────────────────────────────────────────────────────────
// TARGET COORDINATES (X, Z stored for Tower dispatch)
// Y is the live arm position, X and Z are taught/entered by user
// ─────────────────────────────────────────────────────────────
float targetX = 0.0;   // mm, Tower X (horizontal)
float targetZ = 0.0;   // mm, Tower Z (vertical)

// ─────────────────────────────────────────────────────────────
// RACK SLOT SETTINGS (Advance panel)
//
// User teaches the Row1/Col1 slot coordinate (x0, y0, z0) plus the
// centre-to-centre row/column spacing and the rack size (m rows x
// n columns). Row1/Col1 is the TOP-LEFT slot of the rack. Every
// other slot is derived from that:
//   X = x0 - (col-1) * dCol      (columns run along X; Tower X=0 is
//                                 at the right/xHOME end and X grows
//                                 to the left, so column 1 sits at
//                                 the largest X (left) and each
//                                 further column steps right, i.e.
//                                 toward X=0)
//   Y = y0                       (fork reach is the same for every slot)
//   Z = z0 - (row-1) * dRow      (Tower Z=0 is at the bottom/zHOME
//                                 end and Z grows upward, so row 1
//                                 sits at the top and each further
//                                 row steps down toward Z=0)
//
// Two label systems, both derived from the same (row, col):
//   - "mn" coding notation (row then column digits, e.g. row2/col1 -> "21")
//     used internally / in code.
//   - Alphabet-number physical label (column letter + row number, e.g.
//     row2/col1 -> "A2") used for the physical pick-and-place labelling.
// ─────────────────────────────────────────────────────────────
const int MAX_RACK_ROWS = 12;
const int MAX_RACK_COLS = 12;

float rackX0 = 0.0, rackY0 = 0.0, rackZ0 = 0.0;
float rackDRow = 0.0, rackDCol = 0.0;
int   rackM = 0, rackN = 0;
bool  rackConfigured = false;

// row/col are 1-indexed. Returns false if out of range or not configured yet.
bool getRackSlot(int row, int col, float &x, float &y, float &z, String &label) {
  if (!rackConfigured || row < 1 || row > rackM || col < 1 || col > rackN) return false;
  x = rackX0 - (col - 1) * rackDCol;
  y = rackY0;
  z = rackZ0 - (row - 1) * rackDRow;
  label = String((char)('A' + (col - 1))) + String(row);
  return true;
}

// Maps a physical slot index (1..4, matching the IR sensor / ESP-NOW
// slotOccupied[] array) to its taught rack label (e.g. "A1"), in the same
// row-major order as the slot2/3/4 coordinate offsets in handlePickPlace()
// below (slot2 = row1/col2, slot3 = row2/col1, slot4 = row2/col2).
// Falls back to the plain slot number until a rack has been configured.
String rackSlotLabelFor(int physicalSlot) {
  if (rackConfigured && rackN > 0) {
    int idx = physicalSlot - 1;
    int row = (idx / rackN) + 1;
    int col = (idx % rackN) + 1;
    float x, y, z; String label;
    if (getRackSlot(row, col, x, y, z, label)) return label;
  }
  return String(physicalSlot);
}

// ESP-NOW rack-slot message received from the sensor/controller ESP32.
// Both ESP32 devices must use this exact field order and data types.
typedef struct {
  bool slotOccupied[4];
  int  rawValue[4];
  unsigned long counter;
} SlotMessage;

SlotMessage slotMessage = {};
bool slotDataReceived = false;

// ── ASRS Objects ─────────────────────────────────────────────
ASRS_Comm_ESPNow espNowCommunication;
ASRS_Master master(espNowCommunication);
ASRS_ESPNow_MasterSession espNowSession(espNowCommunication);

bool wasConnected = false;   // tracks connection state changes for clean logging

// ─────────────────────────────────────────────────────────────
// COMBINED ESP-NOW RECEIVE CALLBACK
//
// ESP32 only allows ONE esp_now_register_recv_cb() at a time —
// both the rack-slot receiver and the ASRS Tower link need to
// see incoming packets, so this single callback inspects each
// packet and routes it to the right place:
//   - Matches RACK_MAC + correct length -> rack slot data
//   - Everything else -> forwarded to ASRS_Comm_ESPNow, which
//     handles pairing/heartbeat/travel/status packets from the
//     Tower internally.
// ─────────────────────────────────────────────────────────────
void handleCombinedReceive(const uint8_t *senderMac, const uint8_t *data, int length) {
  if (senderMac != nullptr &&
      memcmp(senderMac, RACK_MAC, sizeof(RACK_MAC)) == 0 &&
      length == sizeof(SlotMessage)) {
    memcpy(&slotMessage, data, sizeof(slotMessage));
    if (!slotDataReceived) Serial.println("ESP-NOW: receiving rack slot data");
    slotDataReceived = true;
    return;
  }

  // Not a rack-slot packet — hand it to the ASRS Tower protocol handler
  ASRS_Comm_ESPNow::processReceivedBytes(senderMac, data, length);
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void combinedReceiveCallback(const esp_now_recv_info_t *info, const uint8_t *data, int length) {
  const uint8_t *senderMac = info == nullptr ? nullptr : info->src_addr;
  handleCombinedReceive(senderMac, data, length);
}
#else
void combinedReceiveCallback(const uint8_t *mac, const uint8_t *data, int length) {
  handleCombinedReceive(mac, data, length);
}
#endif

// ─────────────────────────────────────────────────────────────
// WEB INTERFACE
// ─────────────────────────────────────────────────────────────
String webpage = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<title>ASRS Arm Control</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
* { box-sizing: border-box; }

body {
  font-family: Arial;
  background: #0f172a;
  color: white;
  text-align: center;
  margin: 0;
  padding: 10px;
}

h2 {
  color: #e2e8f0;
  margin-bottom: 4px;
}

.subtitle {
  font-size: 12px;
  color: #475569;
  margin-bottom: 12px;
}

.row {
  display: flex;
  flex-wrap: wrap;
  justify-content: center;
}

.card {
  background: #1e293b;
  padding: 15px;
  margin: 8px;
  border-radius: 12px;
  width: 320px;
  vertical-align: top;
  text-align: center;
}

.card h3 {
  margin: 0 0 12px 0;
  color: #94a3b8;
  font-size: 13px;
  text-transform: uppercase;
  letter-spacing: 1px;
}

button {
  padding: 10px;
  margin: 5px;
  width: 90px;
  border-radius: 8px;
  border: none;
  cursor: pointer;
  color: #0f172a;
  font-weight: bold;
  font-size: 13px;
}

.btn-green  { background: #22c55e; }
.btn-red    { background: #ef4444; }
.btn-blue   { background: #3b82f6; }
.btn-yellow { background: #f59e0b; }
.btn-grey   { background: #334155; color: #94a3b8; }
.btn-purple { background: #a855f7; }
.btn-wide   { width: 120px; }

input[type=text], input[type=number] {
  padding: 8px;
  width: 80%;
  margin: 4px auto;
  background: #0f172a;
  color: white;
  border: 1px solid #334155;
  border-radius: 6px;
  display: block;
  text-align: center;
}

/* Dark input style used by Advance preview */
input.dark-input { padding: 8px; width: 80%; margin: 4px auto; background: #071018; color: #cfe7ff; border: 1px solid #203241; border-radius: 6px; display: block; text-align: center; }
input.dark-input::placeholder { color: #8fa6bf; }

/* ── Coordinate Display ── */
.coord-grid {
  display: flex;
  justify-content: space-around;
  margin: 8px 0;
  gap: 6px;
}

.coord-block {
  background: #0f172a;
  border: 1px solid #334155;
  border-radius: 10px;
  padding: 10px 6px;
  flex: 1;
}

.coord-axis {
  font-size: 11px;
  color: #64748b;
  margin-bottom: 4px;
  letter-spacing: 1px;
}

.coord-value {
  font-size: 20px;
  font-weight: bold;
  letter-spacing: 0.5px;
}

.coord-unit {
  font-size: 10px;
  color: #475569;
  margin-top: 2px;
}

.coord-dir {
  font-size: 10px;
  margin-top: 4px;
}

.x-color  { color: #f87171; }   /* red   */
.y-color  { color: #38bdf8; }   /* blue  */
.z-color  { color: #4ade80; }   /* green */

.dir-left   { color: #f59e0b; }
.dir-right  { color: #22c55e; }
.dir-centre { color: #64748b; }

/* ── Speed Slider ── */
input[type=range] {
  -webkit-appearance: none;
  width: 85%;
  height: 6px;
  border-radius: 4px;
  background: #334155;
  outline: none;
  margin: 8px 0;
}
input[type=range]::-webkit-slider-thumb {
  -webkit-appearance: none;
  width: 18px; height: 18px;
  border-radius: 50%;
  background: #3b82f6;
  cursor: pointer;
}

.speed-display {
  font-size: 22px;
  font-weight: bold;
  color: #38bdf8;
}

.speed-note {
  font-size: 10px;
  color: #475569;
  margin-top: 4px;
}

/* ── Teach section ── */
.teach-row {
  display: flex;
  align-items: center;
  justify-content: center;
  gap: 6px;
  margin: 6px 0;
}

.teach-label {
  font-size: 13px;
  font-weight: bold;
  width: 24px;
  text-align: right;
}

.teach-input {
  width: 120px !important;
  display: inline-block !important;
}

.send-status {
  font-size: 11px;
  color: #64748b;
  margin-top: 6px;
}

/* ── Tower status badge ── */
.tower-badge {
  display: inline-block;
  padding: 3px 10px;
  border-radius: 20px;
  font-size: 11px;
  font-weight: bold;
  margin: 6px 4px 0 4px;
}

.badge-idle  { background: #1e3a2f; color: #4ade80; border: 1px solid #4ade80; }
.badge-busy  { background: #3b2a08; color: #fbbf24; border: 1px solid #fbbf24; }
.badge-error { background: #3b0f0f; color: #f87171; border: 1px solid #f87171; }

#status {
  font-size: 12px;
  color: #64748b;
  margin-top: 10px;
}

/* Main panel styles to match the provided design */
.main-panel { max-width:700px; margin:12px auto; padding:18px; background:#111827; border-radius:14px; border:1px solid #0f172a; }
.status-pill { display:inline-block; padding:10px 26px; border-radius:22px; font-weight:800; color:#fbbf24; background:#3b2a08; border:1px solid #fbbf24; font-size:15px; }
.slot-grid { display:grid; grid-template-columns:repeat(2, 1fr); gap:12px; margin:14px 0; }
.slot { padding:20px; border-radius:12px; font-size:18px; font-weight:bold; color:white; }
.slot small{ display:block; font-size:12px; font-weight:normal; margin-top:6px; }
.pick-place-row { display:flex; gap:12px; justify-content:center; margin-top:10px; }
.btn-pick { background:#16a34a; color:#021010; padding:12px 36px; border-radius:12px; border:none; font-weight:bold; }
.btn-place{ background:#f59e0b; color:#081124; padding:12px 36px; border-radius:12px; border:none; font-weight:bold; }
.homed-pill { display:inline-block; padding:10px 30px; border-radius:28px; background:#1e3a2f; color:#4ade80; font-weight:800; border:1px solid #4ade80; margin-top:14px; }
.advance-link { text-decoration:underline; color:#94a3b8; display:block; margin-top:10px; }

/* Boxed panels matching the screenshot */
.panel-card {
  max-width:700px;
  margin:14px auto;
  border-radius:16px;
  background:transparent;
  border:none;
  padding:8px 10px;
}
.panel-title { text-align:center; color:#cfe7ff; font-size:16px; letter-spacing:2px; text-transform:uppercase; margin-bottom:10px; display:inline-block; padding:8px 20px; border-radius:14px; border:1px solid rgba(255,255,255,0.06); background:rgba(255,255,255,0.02); font-weight:800; }
.panel-heading-simple { font-size:14px; color:#cfe7ff; font-weight:800; text-transform:uppercase; letter-spacing:1.5px; margin-bottom:8px; }
.panel-inner { background:#1e293b; border-radius:12px; padding:20px; border:1px solid #334155; }
.status-note { font-size:12px; color:#94a3b8; }
.slot { padding:20px; border-radius:12px; font-size:18px; font-weight:bold; color:#e6eef6; text-align:center; display:flex; flex-direction:column; justify-content:center; align-items:center; min-height:64px; }
.slot small{ display:block; font-size:12px; font-weight:600; margin-top:6px; text-transform:uppercase; color:#e6eef6; }
.btn-pick, .btn-place { display:inline-flex; align-items:center; justify-content:center; height:56px; padding:0 48px; border-radius:28px; font-weight:bold; font-size:18px; }
.btn-pick { background:#16a34a; color:#021010; }
.btn-place{ background:#f59e0b; color:#081124; }
.slot.selected { outline: 3px solid #3b82f6; box-shadow: 0 6px 14px rgba(59,130,246,0.18); }
.slot.occupied { opacity: 0.85; cursor: pointer; box-shadow:none; }
</style>
</head>
<body>

<h2>ASRS Telescopic Fork Control Panel</h2>


<!-- Main boxed panels matching provided design -->
<div class="panel-card">
  <div class="panel-inner" style="text-align:center;">
    <div class="panel-heading-simple">System Operation Status</div>
    <div><span id="opStatusBadge" class="status-pill">MOVING X/Z</span></div>
    <div id="opStatusDetail" class="status-note" style="margin-top:12px;">—</div>
  </div>
</div>

<div class="panel-card">
  <div class="panel-inner" style="text-align:center;">
    <div class="panel-heading-simple">Pick / Place</div>
    <div class="slot-grid">
      <div id="slot1" class="slot" data-slot="1" style="background:#16a34a;">SLOT 1<small>AVAILABLE</small></div>
      <div id="slot2" class="slot" data-slot="2" style="background:#dc2626;">SLOT 2<small>OCCUPIED</small></div>
      <div id="slot3" class="slot" data-slot="3" style="background:#16a34a;">SLOT 3<small>AVAILABLE</small></div>
      <div id="slot4" class="slot" data-slot="4" style="background:#16a34a;">SLOT 4<small>AVAILABLE</small></div>
    </div>
    <div id="slotLink" class="status-note">Waiting for sensor data...</div>

    <div class="pick-place-row">
      <button class="btn-pick" onclick="doPickMain()">PICK</button>
      <button class="btn-place" onclick="doPlaceMain()">PLACE</button>
    </div>

    <div style="text-align:center;margin-top:12px;">
      <span id="homeBadge" class="homed-pill">HOMED</span>
    </div>

    <div style="text-align:center;margin-top:8px;">
      <span id="payloadBadge" class="tower-badge badge-idle">PAYLOAD: NO</span>
    </div>
  </div>
  <a class="advance-link" href="/advance">Advance</a>
</div>

<div id="status">—</div>

<script>
// ── Generic send ─────────────────────────────────────────────
function send(cmd){
  fetch('/cmd?c=' + encodeURIComponent(cmd))
    .then(r => r.text())
    .then(() => {
      showStatus('Sent: ' + cmd);
      if(['r','l','h','s'].includes(cmd)) setTimeout(fetchAll, 400);
    })
    .catch(e => showStatus('Error: ' + e));
}

// ── Y Move by distance ───────────────────────────────────────
function moveDir(dir){
  let v = document.getElementById('mm').value;
  if (!v || v <= 0) { showStatus('Enter Y distance (mm) first'); return; }
  let c = (dir === 'l') ? 'x' : 'e';
  fetch('/cmd?c=' + c + encodeURIComponent(v))
    .then(() => {
      showStatus((dir==='l' ? 'Y- LEFT ' : 'Y+ RIGHT ') + v + ' mm');
      setTimeout(fetchAll, 400);
    });
}

// ── Speed slider ─────────────────────────────────────────────
function onSpeedSlide(val){
  val = parseInt(val);
  const speedEl = document.getElementById('speedVal');
  if (speedEl) speedEl.innerText = val;
  let soft = Math.max(50, Math.ceil(val * val / 14000 * 1.3));
  const softEl = document.getElementById('softZoneNote');
  if (softEl) softEl.innerText = 'Soft zone: ' + soft + ' steps auto-calculated';
}

function applySpeed(){
  let v = document.getElementById('speedSlider').value;
  fetch('/speed?v=' + v)
    .then(() => showStatus('Y speed set to ' + v + ' steps/s'));
}

// ── X / Z Tower command ──────────────────────────────────────
function sendXZ(){
  let x = document.getElementById('xInput').value;
  let z = document.getElementById('zInput').value;
  if (!x || !z) { document.getElementById('xzStatus').innerText = 'Enter both X and Z first'; return; }
  if (x < 500  || x > 2500) { document.getElementById('xzStatus').innerText = 'X out of range (500–2500mm)'; return; }
  if (z < 400  || z > 1600) { document.getElementById('xzStatus').innerText = 'Z out of range (400–1600mm)'; return; }

  fetch('/tower?x=' + x + '&z=' + z)
    .then(r => r.text())
    .then(() => {
      document.getElementById('xzStatus').innerText =
        'Sent to Tower → X=' + x + 'mm  Z=' + z + 'mm';
      // Update coordinate display
      document.getElementById('xVal').innerText = x;
      document.getElementById('zVal').innerText = z;
      showStatus('Tower travel command sent: X=' + x + ' Z=' + z);
    })
    .catch(e => { document.getElementById('xzStatus').innerText = 'Error: ' + e; });
}

function homeXZ(){
  fetch('/tower?home=1')
    .then(() => {
      document.getElementById('xzStatus').innerText = 'Homing command sent to Tower (xHOME=500mm, zHOME=400mm)';
      document.getElementById('xVal').innerText = '500';
      document.getElementById('zVal').innerText = '400';
      showStatus('Tower homing command sent');
    });
}

// ── Pick / Place ──────────────────────────────────────────────
function readPPCoords(){
  let x    = document.getElementById('ppXInput').value;
  let y    = document.getElementById('ppYInput').value;
  let z    = document.getElementById('ppZInput').value;
  let slot = document.getElementById('ppSlotInput').value;
  if (!x || !y || !z) {
    document.getElementById('pickPlaceStatus').innerText = 'Enter X, Y and Z first';
    return null;
  }
  return { x, y, z, slot };
}

function requestPickPlace(mode){
  let c = readPPCoords();
  if (!c) return;

  document.getElementById('pickPlaceStatus').innerText = 'Requesting ' + mode + '...';

  fetch('/pickplace?mode=' + mode + '&x=' + c.x + '&y=' + c.y + '&z=' + c.z + '&slot=' + c.slot)
    .then(r => r.text())
    .then(msg => {
      document.getElementById('pickPlaceStatus').innerText = msg;
      showStatus(mode.toUpperCase() + ': ' + msg);
      setTimeout(fetchTowerStatus, 400);
    })
    .catch(e => { document.getElementById('pickPlaceStatus').innerText = 'Error: ' + e; });
}

function doPick()  { requestPickPlace('pick');  }
function doPlace() { requestPickPlace('place'); }

// ── Tower status poll ────────────────────────────────────────
function fetchTowerStatus(){
  fetch('/towerstatus')
    .then(r => r.json())
    .then(data => {
      // Operation status badge (only present on pages with a raw Tower badge)
      let badge  = document.getElementById('towerStatus');
      let status = data.status || 'UNKNOWN';
      if (badge) {
        badge.innerText = status;
        badge.className = 'tower-badge ' +
          (status === 'Idle'  ? 'badge-idle'  :
           status === 'Busy'  ? 'badge-busy'  : 'badge-error');
      }

      // Limit switches
      setSW('sw-xR', data.xRight);
      setSW('sw-xL', data.xLeft);
      setSW('sw-zT', data.zTop);
      setSW('sw-zB', data.zBtm);

      // Overall system homing (X, Y and Z all homed) — main page shows one
      // combined badge rather than per-axis status.
      let hb = document.getElementById('homeBadge');
      if (hb) {
        let allHomed = !!data.yHomed && !!data.towerHomed;
        if (allHomed) {
          hb.innerText = 'HOMED';
          hb.className = 'tower-badge badge-idle';
        } else {
          hb.innerText = 'HOMING...';
          hb.className = 'tower-badge badge-busy';
        }
      }

      // Overall system operation status (Idle / Busy / Moving.. / Homing.. /
      // Probing.. / Picking / Placing / Done.. / Error..)
      let opBadge  = document.getElementById('opStatusBadge');
      let opDetail = document.getElementById('opStatusDetail');
      let opStatus = data.opStatus || 'Unknown';

      if (opBadge) {
        opBadge.innerText = opStatus.toUpperCase();

        if (opStatus.startsWith('Error')) {
          opBadge.className = 'tower-badge badge-error';
          if (opDetail) opDetail.innerText = opStatus;
        } else if (opStatus === 'Idle') {
          opBadge.className = 'tower-badge badge-idle';
          if (opDetail) opDetail.innerText = 'Ready for pick / place.';
        } else if (opStatus.startsWith('Done')) {
          opBadge.className = 'tower-badge badge-idle';
          if (opDetail) opDetail.innerText = opStatus + ' — ready for next operation.';
        } else {
          opBadge.className = 'tower-badge badge-busy';
          if (opDetail) opDetail.innerText = opStatus + ' in progress...';
        }
      }

      // System startup sequence banner (if present)
      let seqBadge   = document.getElementById('seqBadge');
      let seqMessage = document.getElementById('seqMessage');
      let seqRetry   = document.getElementById('seqRetryBtn');
      let stage      = data.systemStage || 'Unknown';

      if (seqBadge) {
        seqBadge.innerText = stage.toUpperCase();

        if (stage === 'Error') {
          seqBadge.className   = 'tower-badge badge-error';
          if (seqMessage) seqMessage.innerText = data.systemError || 'Something went wrong.';
          if (seqRetry) seqRetry.style.display = 'inline-block';
        } else if (stage === 'Ready') {
          seqBadge.className   = 'tower-badge badge-idle';
          if (seqMessage) seqMessage.innerText = 'System ready — Y and Tower both homed.';
          if (seqRetry) seqRetry.style.display = 'none';
        } else {
          seqBadge.className   = 'tower-badge badge-busy';
          if (seqMessage) seqMessage.innerText = 'Startup sequence in progress: ' + stage + '...';
          if (seqRetry) seqRetry.style.display = 'none';
        }
      }
    })
    .catch(() => {
      let badge = document.getElementById('towerStatus');
      if (badge) {
        badge.innerText = 'NO RESPONSE';
        badge.className = 'tower-badge badge-error';
      }
    });
}

function retryHoming(){
  fetch('/retryhoming')
    .then(() => { showStatus('Retry requested — re-attempting Tower homing'); setTimeout(fetchTowerStatus, 300); });
}

function setSW(id, triggered){
  let el = document.getElementById(id);
  if (!el) return;
  if (triggered) {
    el.style.color  = '#f87171';
    el.style.border = '1px solid #f87171';
  } else {
    el.style.color  = '#4ade80';
    el.style.border = '1px solid #4ade80';
  }
}

// Physical slot label (e.g. "A1"), as taught in the Advance -> Rack Slot
// Settings panel. Falls back to the plain slot number until a rack is set.
let slotLabels = ['1','2','3','4'];
// Occupied state per physical slot (1..4, index 0..3), mirrored from /slots
// so selection and PICK/PLACE validation can reason about it client-side.
let slotOccupiedState = [false, false, false, false];

function fetchSlots(){
  fetch('/slots')
    .then(r => r.json())
    .then(data => {
      document.getElementById('slotLink').innerText = data.received ?
        'ESP-NOW LIVE  |  Packet: ' + data.counter : 'Waiting for sensor data...';
      if (data.labels && data.labels.length === 4) slotLabels = data.labels;
      for (let i = 0; i < 4; i++) {
        let idx = i + 1;
        let slot = document.getElementById('slot' + idx);
        let occupied = !!data.occupied[i];
        slotOccupiedState[i] = occupied;
        slot.style.background = occupied ? '#dc2626' : '#16a34a';
        slot.innerHTML = 'SLOT ' + slotLabels[i] + '<br><small>' +
          (occupied ? 'OCCUPIED' : 'AVAILABLE') + '</small>';
        // Occupied/available only changes the colour + label above — a
        // slot must stay selectable either way, since an occupied slot is
        // exactly the one you PICK from (only PLACE is disallowed there).
        slot.classList.toggle('occupied', occupied);
        if (!slot._clickHandler) {
          slot._clickHandler = function(){ selectSlot(idx); };
          slot.addEventListener('click', slot._clickHandler);
          slot.style.cursor = 'pointer';
        }
        // keep the selection highlight in sync even after innerHTML/background changes
        slot.classList.toggle('selected', selectedSlot === idx);
      }
    })
    .catch(() => { document.getElementById('slotLink').innerText = 'Slot monitor unavailable'; });
}

// Selection state for main page slots
let selectedSlot = null;
function selectSlot(n){
  let slot = document.getElementById('slot' + n);
  if (!slot) return;
  let label = slotLabels[n - 1] || n;
  // clear previous
  if (selectedSlot && selectedSlot !== n){
    let prev = document.getElementById('slot' + selectedSlot);
    if (prev) prev.classList.remove('selected');
  }
  // toggle
  if (selectedSlot === n){
    slot.classList.remove('selected'); selectedSlot = null; showStatus('Slot deselected');
  } else {
    slot.classList.add('selected'); selectedSlot = n; showStatus('Slot ' + label + ' selected');
  }
}

function doPickMain(){
  if (!selectedSlot) { showStatus('Select a slot first'); return; }
  let label = slotLabels[selectedSlot - 1] || selectedSlot;
  if (!slotOccupiedState[selectedSlot - 1]) { showStatus('Slot ' + label + ' is empty — nothing to pick'); return; }
  if (armPayloadDetected) { showStatus('Arm already carrying a payload — place it first'); return; }
  fetch('/pickplace?mode=pick&slot=' + selectedSlot)
    .then(r => r.text())
    .then(msg => { showStatus('PICK (' + label + '): ' + msg); setTimeout(fetchTowerStatus,400); })
    .catch(e => showStatus('Error: ' + e));
}

function doPlaceMain(){
  if (!selectedSlot) { showStatus('Select a slot first'); return; }
  let label = slotLabels[selectedSlot - 1] || selectedSlot;
  if (slotOccupiedState[selectedSlot - 1]) { showStatus('Slot ' + label + ' is occupied — pick it first'); return; }
  if (!armPayloadDetected) { showStatus('Arm has no payload — nothing to place'); return; }
  fetch('/pickplace?mode=place&slot=' + selectedSlot)
    .then(r => r.text())
    .then(msg => { showStatus('PLACE (' + label + '): ' + msg); setTimeout(fetchTowerStatus,400); })
    .catch(e => showStatus('Error: ' + e));
}

// ── Position fetch ───────────────────────────────────────────
// Arm payload state, mirrored from /pos so PICK/PLACE validation can
// reason about it client-side (same rule as pick_place_checker() on
// the device: PICK needs an empty arm + occupied slot, PLACE needs a
// loaded arm + empty slot).
let armPayloadDetected = false;

function fetchAll(){
  fetch('/pos')
    .then(r => r.json())
    .then(data => {
      let mm    = data.mm.toFixed(1);
      let absMM = Math.abs(data.mm).toFixed(1);

      armPayloadDetected = !!data.payloadDetected;

      // yVal/ySteps/yDir belong to the detailed Y-axis display, not present
      // on this simplified page — update only if present, never let a
      // missing one block the homed/payload badges below.
      let yValEl = document.getElementById('yVal');
      if (yValEl) yValEl.innerText = mm;
      let yStepsEl = document.getElementById('ySteps');
      if (yStepsEl) yStepsEl.innerText = data.steps + ' steps';

      // homeBadge (overall system homing, X+Y+Z) is driven by fetchTowerStatus()
      // instead — it's the only poll that knows both the Y-axis state and the
      // Tower's X/Z state together.

      let payloadEl = document.getElementById('payloadBadge');
      if (payloadEl) {
        if (data.payloadDetected) {
          payloadEl.innerText = 'PAYLOAD: YES';
          payloadEl.className = 'tower-badge badge-busy';
        } else {
          payloadEl.innerText = 'PAYLOAD: NO';
          payloadEl.className = 'tower-badge badge-idle';
        }
      }

      let dirEl = document.getElementById('yDir');
      if (dirEl) {
        if (Math.abs(data.mm) < 0.5) {
          dirEl.innerText = 'At Centre';
          dirEl.className = 'coord-dir dir-centre';
        } else if (data.mm < 0) {
          dirEl.innerText = '◀ ' + absMM + 'mm LEFT';
          dirEl.className = 'coord-dir dir-left';
        } else {
          dirEl.innerText = '▶ ' + absMM + 'mm RIGHT';
          dirEl.className = 'coord-dir dir-right';
        }
      }
    })
    .catch(() => {
      let yValEl = document.getElementById('yVal');
      if (yValEl) yValEl.innerText = 'ERR';
    });
}

// ── Manual ───────────────────────────────────────────────────
function manual(){
  let c = document.getElementById('cmd').value;
  if (!c) { showStatus('Enter a command first'); return; }
  fetch('/cmd?c=' + encodeURIComponent(c))
    .then(() => { showStatus('Sent: ' + c); setTimeout(fetchAll, 400); });
}

function showStatus(msg){
  document.getElementById('status').innerText = msg;
}

// ── Init ─────────────────────────────────────────────────────
window.onload = function(){
  fetchAll();
  fetchSlots();
  fetchTowerStatus();
  onSpeedSlide(1000);
  // Advance link: try device endpoint first, fallback to local preview
  (function attachAdvanceFallback(){
    try{
      const a = document.querySelector('.advance-link');
      if(!a) return;
      // default: local preview file so clicks without JS still work
      a.href = 'pickplace_advance.html';
      a.addEventListener('click', function(ev){
        ev.preventDefault();
        fetch('/advance', { method: 'GET', cache: 'no-store' })
          .then(res => { if (res.ok) window.location = '/advance'; else window.location = a.href; })
          .catch(() => { window.location = a.href; });
      });
    }catch(e){}
  })();
};
setInterval(fetchAll, 1000);
setInterval(fetchSlots, 1000);
setInterval(fetchTowerStatus, 1000);
</script>

</body>
</html>
)rawliteral";

// Secondary detailed status / manual control page (Advance)
String webpageAdvance = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<title>ASRS Arm — Advance Panel</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
* { box-sizing: border-box; }
body { font-family: 'Arial', sans-serif; background: #111318; color: #e6eef6; margin:0; padding:18px; }
.container { max-width:920px; margin:0 auto; }
.header { background:transparent; padding:0; margin-bottom:8px; }
.header h1 { margin:0; color:#cfe7ff; font-size:22px; letter-spacing:1px; text-align:center; font-weight:800; }
.grid { display:grid; grid-template-columns: 1fr 420px; gap:10px; align-items:stretch; }
.card { background:#0f172a; border-radius:12px; padding:14px; border:1px solid #22303a; }
.card-title { text-align:center; font-size:14px; letter-spacing:1.5px; color:#cfe7ff; font-weight:800; margin-bottom:10px; display:inline-block; padding:8px 14px; border-radius:10px; border:3px solid rgba(255,255,255,0.06); background: rgba(255,255,255,0.01); }
.small-note { color:#94a3b8; font-size:12px; }
.row-cards { display:grid; grid-template-columns:repeat(2,1fr); gap:12px; }
.badge { display:inline-block; padding:8px 14px; border-radius:18px; font-weight:700; font-size:14px; }
.badge-yellow { background:#f59e0b; color:#081124; border:2px solid rgba(180,83,9,0.25); }
.badge-green { background:#16a34a; color:#021010; }
.badge-red { background:#dc2626; color:#081124; }
.badge-muted { background:#22303a; color:#94a3b8; border:1px solid rgba(255,255,255,0.03); }
.homing-box { background:transparent; border-radius:10px; padding:0; border:none; }
.homing-row{ display:flex; gap:12px; align-items:center; justify-content:center; }
.homing-axis { text-align:left; }
.homing-axis .label{ font-size:13px; color:#94a3b8; }
.homing-axis .status{ margin-top:6px; }
.homing-row{ display:flex; flex-direction:row; gap:12px; }
.homing-axis { display:flex; flex-direction:column; justify-content:center; align-items:center; }
.homing-axis .label{ font-size:13px; color:#94a3b8; font-weight:700; text-transform:uppercase; }
.homing-axis .status{ margin:0; }
.homing-row .btn-probe { align-self:center; }
.btn { padding:10px 14px; border-radius:8px; font-weight:800; border:none; cursor:pointer; }
.btn-probe { background:#f59e0b; color:#081124; }
  .btn-purple { background:#8b5cf6; color:white; }
  .btn-blue { background:#3b82f6; color:#081124; border:none; box-shadow:none; }
  .btn-grey { background:#2f4756; color:#e6eef6; border:none; box-shadow:none; }
.coord-grid { display:flex; gap:8px; justify-content:space-between; }
.coord { background:transparent; border-radius:8px; padding:6px 4px; flex:1; text-align:center; border:none; }
.coord .axis{ font-size:12px; color:#94a3b8; }
.coord .val{ font-size:20px; font-weight:800; margin-top:6px; }
.controls { background:transparent; border-radius:10px; padding:6px 4px; border:none; }
.range { width:100%; }
  .manual-move { display:flex; gap:8px; margin-top:6px; justify-content:center; }
  .move-btn { background:#3b82f6; color:#081124; padding:10px 14px; border-radius:12px; font-weight:800; font-size:15px; min-width:100px; border:none; box-shadow:none; }
  .refresh { display:flex; flex-direction:column; align-items:center; justify-content:center; gap:4px; margin:6px auto 0; padding:10px 12px; border-radius:12px; background:#17232e; border:1px solid #2a3d49; width:130px; text-align:center; color:#cfe7ff; font-weight:800; cursor:pointer; z-index:2; display:inline-flex; }
  .refresh .icon { font-size:18px; line-height:1; }
  input.dark-input { width:100%; padding:8px 10px; border-radius:8px; background:#071018; border:1px solid #203241; color:#cfe7ff; }
  input.dark-input::placeholder { color:#8fa6bf; }
.limit-badges { display:flex; gap:8px; justify-content:center; flex-wrap:wrap; }
.limit-badges .badge { min-width:72px; text-align:center; }
.footer-note { font-size:12px; color:#94a3b8; text-align:center; margin-top:10px; }
  .split { display:flex; flex-direction:column; gap:4px; }
.grid > div:nth-child(2) { display:flex; flex-direction:column; gap:10px; }

/* Ensure each column stretches so left and right stacks have equal overall height */
.panel-card { flex: none; }
  .manual-command { text-align:center; }
  .manual-command input { width:70%; max-width:320px; padding:10px; border-radius:8px; background:transparent; border:1px solid rgba(255,255,255,0.03); color:#e6eef6; text-align:center; display:block; margin:0 auto; }
.return-link { display:block; color:#94a3b8; text-decoration:underline; margin-top:8px; }
/* --- Match main page panel + badge styles --- */
.panel-card {
  max-width:700px;
  margin:4px 0;
  border-radius:12px;
  background:transparent;
  border:none;
  padding:4px 6px;
}
.panel-title { text-align:center; color:#cfe7ff; font-size:16px; letter-spacing:2px; text-transform:uppercase; margin-bottom:10px; display:inline-block; padding:8px 20px; border-radius:14px; border:1px solid rgba(255,255,255,0.06); background:rgba(255,255,255,0.02); font-weight:800; }
.panel-heading-simple { font-size:14px; color:#cfe7ff; font-weight:800; text-transform:uppercase; letter-spacing:1.5px; margin-bottom:8px; display:block; text-align:center; width:100%; }
  .panel-inner { background:#1e2937; border-radius:12px; padding:8px; border:1px solid #334155; display:flex; flex-direction:column; justify-content:space-between; min-height:80px; }
  .panel-card.tall .panel-inner { min-height:150px; }
  .status-pill { display:inline-block; padding:10px 26px; border-radius:22px; font-weight:800; color:#fbbf24; background:#3b2a08; border:1px solid #fbbf24; font-size:15px; }
  .tower-badge { display: inline-block; padding: 6px 12px; border-radius:18px; font-size:12px; font-weight:700; margin: 6px 4px 0 4px; }
  .panel-inner .tower-badge { font-size:15px; padding:8px 14px; }
  .pair-label { font-size:15px; color:#e6eef6; font-weight:800; }
.badge-idle  { background: #1e3a2f; color: #4ade80; border: 1px solid #4ade80; }
.badge-busy  { background: #3b2a08; color: #fbbf24; border: 1px solid #fbbf24; }
.badge-error { background: #3b0f0f; color: #f87171; border: 1px solid #f87171; }
.status-note { font-size:12px; color:#94a3b8; }
</style>
</head>
<body>
<div class="container">
  <div class="header"><h1>ASRS Telescopic Fork Control Panel</h1></div>
  <a class="return-link" href="/">Return</a>
  <div class="grid">
    <div class="split">
      <div class="panel-card tall">
        <div class="panel-inner" style="text-align:center;">
          <div class="panel-heading-simple">SYSTEM OPERATION STATUS</div>
          <div><span id="advOpBadge" class="status-pill">MOVING X/Z</span></div>
          <div id="advOpDetail" class="status-note" style="margin-top:6px;">—</div>

          <div style="margin-top:6px;text-align:left;">
            <div class="status-note">PAIRING STATUS</div>
            <div style="margin-top:6px;display:flex;flex-direction:column;gap:6px;">
              <div style="display:flex;justify-content:space-between;align-items:center;">
                <div class="pair-label">Arm ⇄ Rack</div>
                <div id="advPairRack" class="tower-badge badge-idle">PAIRED</div>
              </div>
              <div style="display:flex;justify-content:space-between;align-items:center;">
                <div class="pair-label">Arm ⇄ Tower</div>
                <div id="advPairTower" class="tower-badge badge-busy">PAIRING...</div>
              </div>
            </div>
          </div>
        </div>
      </div>

      <div class="panel-card">
        <div class="panel-inner">
          <div class="panel-heading-simple">HOMING STATUS</div>
        
          <div class="homing-box">
            <div class="homing-row">
              <div class="homing-axis">
                <div class="label">Y Axis</div>
                <div id="advYHome" class="status"><span class="tower-badge badge-idle">HOMED</span></div>
              </div>
              <div class="homing-axis">
                <div class="label">X Axis</div>
                <div id="advXHome" class="status"><span class="tower-badge badge-idle">HOMED</span></div>
              </div>
              <div class="homing-axis">
                <div class="label">Z Axis</div>
                <div id="advZHome" class="status"><span class="tower-badge badge-busy">HOMING...</span></div>
              </div>
              <button class="btn btn-probe" onclick="probe()" title="Runs the Y-axis (fork arm) limit-switch homing sequence">PROBE Y</button>
            </div>
          </div>
        </div>
      </div>

      <div class="panel-card">
        <div class="panel-inner" style="text-align:center;">
          <div class="panel-heading-simple">TOWER COMMUNICATION STATUS</div>
          <div style="margin-top:6px;"><span id="advTowerBadge" class="tower-badge badge-busy">Busy</span></div>
          <div style="margin-top:6px;" class="status-note">Limit switches</div>
          <div class="limit-badges" style="margin-top:6px;">
            <div id="adv-xR" class="tower-badge badge-idle">xRight</div>
            <div id="adv-xL" class="tower-badge badge-idle">xLeft</div>
            <div id="adv-zT" class="tower-badge badge-idle">zTop</div>
            <div id="adv-zB" class="tower-badge badge-idle">zBtm</div>
          </div>
          <div style="text-align:center;margin-top:6px;"><button class="btn btn-grey" onclick="fetchTower()">⟳ POLL TOWER</button></div>
        </div>
      </div>

      <div class="panel-card">
        <div class="panel-inner">
          <div class="panel-heading-simple">ARM COORDINATE (X, Y, Z)</div>
          <div class="coord-grid" style="margin-top:6px;">
            <div class="coord"><div class="axis">X AXIS</div><div id="advX" class="val">—</div></div>
            <div class="coord"><div class="axis">Y AXIS</div><div id="advY" class="val">—</div></div>
            <div class="coord"><div class="axis">Z AXIS</div><div id="advZ" class="val">—</div></div>
          </div>
        </div>
      </div>

      <div class="panel-card" style="text-align:center;">
        <div class="panel-inner" style="text-align:center;">
          <div class="panel-heading-simple">PAYLOAD STATUS ON ARM</div>
          <div style="margin-top:6px;"><span id="advPayload" class="tower-badge badge-idle">PAYLOAD: NO</span></div>
        </div>
      </div>
      <div style="text-align:center;margin-top:6px;"><button class="refresh" onclick="fetchAll()"><span class="icon">⟳</span><span>REFRESH</span></button></div>
    </div>

    <div>
      <div class="panel-card tall">
        <div class="panel-inner">
          <div class="panel-heading-simple">MANUAL GANTRY MOVE</div>
          <div class="small-note">Y Axis: Move by Distance</div>
          <div style="margin-top:6px;">
            <input id="advYDist" class="dark-input" type="number" placeholder="Y distance (mm)">
            <div class="manual-move">
              <button class="move-btn" onclick="moveAdv('left')">Y- LEFT</button>
              <button class="move-btn" onclick="moveAdv('right')">Y+ RIGHT</button>
            </div>
          </div>
          <hr style="border:none;border-top:1px solid #334155;margin:8px 0;">
          <div class="small-note">X / Z Coordinate of Tower (send to Tower)</div>
          <div style="margin-top:6px;display:flex;gap:8px;">
            <input id="advXInput" class="dark-input" placeholder="e.g. 1500 (mm)" style="flex:1;">
            <input id="advZInput" class="dark-input" placeholder="e.g. 900 (mm)" style="flex:1;">
          </div>
          <div style="margin-top:6px; display:flex; gap:8px;">
            <button class="btn btn-purple" onclick="sendToTower()">SEND TO TOWER</button>
            <button class="btn btn-grey" onclick="homeXZ()">HOME XZ</button>
          </div>
        </div>
      </div>

      <div class="panel-card">
        <div class="panel-inner">
          <div class="panel-heading-simple">Y AXIS — SPEED CONTROL</div>
          <div style="text-align:center;margin-top:6px;"><div id="advSpeedVal" style="font-size:22px;font-weight:800;">1000</div><div class="small-note">steps / sec</div></div>
          <input id="advSpeedSlider" class="range" type="range" min="200" max="2500" step="50" value="1000" oninput="onAdvSlide(this.value)">
          <div style="text-align:center;margin-top:6px;"><button class="btn btn-blue" onclick="applyAdvSpeed()">APPLY SPEED</button></div>
        </div>
      </div>

      <div class="panel-card">
        <div class="panel-inner">
          <div class="panel-heading-simple">Y AXIS — FORK ARM MOTOR</div>
          <div style="display:flex;gap:8px;justify-content:center;margin-top:6px;">
            <button class="btn move-btn" style="background:#16a34a;color:#021010;" onclick="armMotor('on')">ON</button>
            <button class="btn move-btn" style="background:#dc2626;color:#081124;" onclick="armMotor('off')">OFF</button>
          </div>
          <div style="display:flex;gap:8px;justify-content:center;margin-top:6px;">
            <button class="move-btn" onclick="moveAdv('left')">Y- LEFT</button>
            <button class="move-btn" onclick="moveAdv('right')">Y+ RIGHT</button>
          </div>
          <div style="text-align:center;margin-top:6px;"><button class="btn btn-probe" onclick="homeY()">HOME</button></div>
          <div class="small-note" style="text-align:center;margin-top:6px;">Y steps: <span id="advYSteps">0</span></div>
        </div>
      </div>

      <div class="panel-card">
        <div class="panel-inner">
          <div class="panel-heading-simple">MANUAL COMMAND</div>
          <div class="manual-command" style="margin-top:6px;"><input id="advManual" class="dark-input" placeholder="e50 / x50 / h / r / s"></div>
          <div style="text-align:center;margin-top:6px;"><button class="btn btn-grey" onclick="sendManual()">SEND</button></div>
        </div>
      </div>
    </div>
  </div>

  <div class="panel-card" style="max-width:920px;">
    <div class="panel-inner">
      <div class="panel-heading-simple">RACK SLOT SETTINGS</div>
      <div style="max-width:480px;margin:10px auto 0;text-align:left;">
        <label class="small-note" style="display:block;margin:0 0 4px;">Number of rows on the rack</label>
        <input id="rackM" class="dark-input" type="number" min="1" placeholder="e.g. 2">

        <label class="small-note" style="display:block;margin:10px 0 4px;">Number of columns on the rack</label>
        <input id="rackN" class="dark-input" type="number" min="1" placeholder="e.g. 2">

        <hr style="border:none;border-top:1px solid #334155;margin:14px 0;">

        <label class="small-note" style="display:block;margin:0 0 4px;">X coordinate for the top-left slot (row 1, col 1) (mm)</label>
        <input id="rackX0" class="dark-input" type="number" placeholder="e.g. 1500">

        <label class="small-note" style="display:block;margin:10px 0 4px;">Y coordinate for the top-left slot (row 1, col 1) (mm)</label>
        <input id="rackY0" class="dark-input" type="number" placeholder="e.g. 0">

        <label class="small-note" style="display:block;margin:10px 0 4px;">Z coordinate for the top-left slot (row 1, col 1) (mm)</label>
        <input id="rackZ0" class="dark-input" type="number" placeholder="e.g. 900">

        <hr style="border:none;border-top:1px solid #334155;margin:14px 0;">

        <label class="small-note" style="display:block;margin:0 0 4px;">Distance from row to row (mm, top &rarr; bottom)</label>
        <input id="rackDRow" class="dark-input" type="number" placeholder="e.g. 155">

        <label class="small-note" style="display:block;margin:10px 0 4px;">Distance from column to column (mm, left &rarr; right)</label>
        <input id="rackDCol" class="dark-input" type="number" placeholder="e.g. 210">
      </div>
      <div style="display:flex;gap:8px;justify-content:center;margin-top:10px;">
        <button class="btn btn-grey"   onclick="clearRackConfig()">CLEAR</button>
        <button class="btn btn-purple" onclick="setRackConfig()">SET</button>
      </div>
      <div id="rackConfigStatus" class="status-note" style="margin-top:8px;text-align:center;">No rack configured yet.</div>
      <div id="rackPreview" style="margin-top:10px;"></div>
    </div>
  </div>
</div>

<script>
function fetchAll(){
  fetch('/pos').then(r=>r.json()).then(d=>{
    document.getElementById('advY').innerText = (d.mm||0).toFixed(1);
    document.getElementById('advYSteps').innerText = d.steps || 0;
    document.getElementById('advX').innerText = d.x || '—';
    document.getElementById('advZ').innerText = d.z || '—';
    let hb = document.getElementById('advYHome');
    if (d.homed) hb.innerHTML = '<span class="tower-badge badge-idle">HOMED</span>'; else hb.innerHTML = '<span class="tower-badge badge-busy">HOMING...</span>';
    let payloadEl = document.getElementById('advPayload');
    if (d.payloadDetected) { payloadEl.innerText = 'PAYLOAD: YES'; payloadEl.className = 'tower-badge badge-busy'; } else { payloadEl.innerText = 'PAYLOAD: NO'; payloadEl.className = 'tower-badge badge-idle'; }
  }).catch(()=>{});
}
function setAdvSW(id, label, triggered){
  let el = document.getElementById(id);
  if (!el) return;
  el.innerText = label;
  el.className = 'tower-badge ' + (triggered ? 'badge-busy' : 'badge-idle');
}

function fetchTower(){
  fetch('/towerstatus').then(r=>r.json()).then(d=>{
    document.getElementById('advTowerBadge').innerText = d.status || 'Unknown';

    setAdvSW('adv-xR', 'xRight', d.xRight);
    setAdvSW('adv-xL', 'xLeft',  d.xLeft);
    setAdvSW('adv-zT', 'zTop',   d.zTop);
    setAdvSW('adv-zB', 'zBtm',   d.zBtm);

    let op = d.opStatus || '—';
    document.getElementById('advOpBadge').innerText = op;
    document.getElementById('advOpDetail').innerText = d.opStatusDetail || '—';

    let xhb = document.getElementById('advXHome');
    if (xhb) xhb.innerHTML = d.towerHomed ?
      '<span class="tower-badge badge-idle">HOMED</span>' : '<span class="tower-badge badge-busy">HOMING...</span>';
    let zhb = document.getElementById('advZHome');
    if (zhb) zhb.innerHTML = d.towerHomed ?
      '<span class="tower-badge badge-idle">HOMED</span>' : '<span class="tower-badge badge-busy">HOMING...</span>';

    let pairRack = document.getElementById('advPairRack');
    if (pairRack) {
      pairRack.innerText = d.rackLinkReady ? 'PAIRED' : 'WAITING...';
      pairRack.className = 'tower-badge ' + (d.rackLinkReady ? 'badge-idle' : 'badge-busy');
    }
    let pairTower = document.getElementById('advPairTower');
    if (pairTower) {
      pairTower.innerText = d.towerLinkReady ? 'PAIRED' : 'PAIRING...';
      pairTower.className = 'tower-badge ' + (d.towerLinkReady ? 'badge-idle' : 'badge-busy');
    }
  }).catch(()=>{});
}
function onAdvSlide(v){ document.getElementById('advSpeedVal').innerText = v; }
function applyAdvSpeed(){ let v=document.getElementById('advSpeedSlider').value; fetch('/speed?v='+v).then(()=>alert('Speed applied: '+v)); }
function moveAdv(direction){ let v=document.getElementById('advYDist').value||50; let c = (direction==='left')?'x':'e'; fetch('/cmd?c='+c+encodeURIComponent(v)).then(()=>fetchAll()); }
function sendToTower(){ let x=document.getElementById('advXInput').value; let z=document.getElementById('advZInput').value; fetch('/tower?x='+x+'&z='+z).then(()=>fetchTower()); }
function probe(){ fetch('/cmd?c=probe').then(()=>fetchAll()); }
function sendManual(){ let v=document.getElementById('advManual').value; if(!v) return; fetch('/cmd?c='+encodeURIComponent(v)).then(()=>alert('Sent')); }
function armMotor(s){ fetch('/cmd?c='+(s==='on'?'mon':'moff')).then(()=>fetchAll()); }
function homeXZ(){ fetch('/tower?home=1').then(()=>fetchTower()); }
function homeY(){ fetch('/cmd?c=h').then(()=>fetchAll()); }

// ── Rack Slot Settings ───────────────────────────────────────
function clearRackConfig(){
  ['rackX0','rackY0','rackZ0','rackDRow','rackDCol','rackM','rackN'].forEach(function(id){
    document.getElementById(id).value = '';
  });
  document.getElementById('rackConfigStatus').innerText = 'Inputs cleared.';
  document.getElementById('rackPreview').innerHTML = '';
}

function setRackConfig(){
  let x0   = document.getElementById('rackX0').value;
  let y0   = document.getElementById('rackY0').value;
  let z0   = document.getElementById('rackZ0').value;
  let drow = document.getElementById('rackDRow').value;
  let dcol = document.getElementById('rackDCol').value;
  let m    = document.getElementById('rackM').value;
  let n    = document.getElementById('rackN').value;

  if (x0==='' || y0==='' || z0==='' || drow==='' || dcol==='' || m==='' || n===''){
    document.getElementById('rackConfigStatus').innerText = 'Please fill in all fields before SET.';
    return;
  }
  if (parseInt(m) < 1 || parseInt(n) < 1){
    document.getElementById('rackConfigStatus').innerText = 'Rows and columns must be at least 1.';
    return;
  }

  let url = '/rackconfig?x0=' + encodeURIComponent(x0) + '&y0=' + encodeURIComponent(y0) +
            '&z0=' + encodeURIComponent(z0) + '&drow=' + encodeURIComponent(drow) +
            '&dcol=' + encodeURIComponent(dcol) + '&m=' + encodeURIComponent(m) +
            '&n=' + encodeURIComponent(n);

  fetch(url).then(r => r.json()).then(data => {
    document.getElementById('rackConfigStatus').innerText =
      'Rack set: ' + data.m + ' row(s) x ' + data.n + ' column(s).';
    renderRackPreview(data);
  }).catch(e => {
    document.getElementById('rackConfigStatus').innerText = 'Error: ' + e;
  });
}

function fetchRackConfig(){
  fetch('/rackconfig').then(r => r.json()).then(data => {
    if (data.configured){
      document.getElementById('rackX0').value   = data.x0;
      document.getElementById('rackY0').value   = data.y0;
      document.getElementById('rackZ0').value   = data.z0;
      document.getElementById('rackDRow').value = data.drow;
      document.getElementById('rackDCol').value = data.dcol;
      document.getElementById('rackM').value    = data.m;
      document.getElementById('rackN').value    = data.n;
      document.getElementById('rackConfigStatus').innerText =
        'Current rack: ' + data.m + ' row(s) x ' + data.n + ' column(s).';
      renderRackPreview(data);
    }
  }).catch(()=>{});
}

function renderRackPreview(data){
  let el = document.getElementById('rackPreview');
  if (!data.slots || data.slots.length === 0){ el.innerHTML = ''; return; }
  let html = '<div class="small-note" style="margin-bottom:6px;text-align:center;">Coding notation (mn) &rarr; Physical label</div>';
  html += '<div style="display:grid;grid-template-columns:repeat(' + data.n + ',1fr);gap:6px;">';
  data.slots.forEach(function(s){
    html += '<div style="background:#0f172a;border:1px solid #334155;border-radius:8px;padding:6px;text-align:center;">' +
              '<div style="font-size:11px;color:#94a3b8;">' + s.mn + '</div>' +
              '<div style="font-size:16px;font-weight:800;color:#cfe7ff;">' + s.label + '</div>' +
              '<div style="font-size:10px;color:#64748b;">X' + s.x + ' Y' + s.y + ' Z' + s.z + '</div>' +
            '</div>';
  });
  html += '</div>';
  el.innerHTML = html;
}

window.onload = function(){ fetchAll(); fetchTower(); fetchRackConfig();
  try{
    var r = document.querySelector && document.querySelector('.return-link');
    if (r) r.addEventListener('click', function(ev){
      ev.preventDefault();
      // Prefer the local preview file when available (Live Server)
      fetch('/pickplace_withrackcoords.html',{method:'GET',cache:'no-store'})
        .then(function(res){ if (res.ok) { window.location = '/pickplace_withrackcoords.html'; } else { return fetch('/',{method:'GET',cache:'no-store'}).then(function(r2){ if (r2.ok) window.location = '/'; else window.location = '/pickplace_withrackcoords.html'; }); } })
        .catch(function(){ // network error -> try device root, then fallback to local
          fetch('/',{method:'GET',cache:'no-store'}).then(function(r2){ if (r2.ok) window.location = '/'; else window.location = '/pickplace_withrackcoords.html'; }).catch(function(){ window.location = '/pickplace_withrackcoords.html'; });
        });
    });
  }catch(e){}
};
setInterval(fetchAll, 1000);
setInterval(fetchTower, 1000);
</script>
</body>
</html>
)rawliteral";

// ─────────────────────────────────────────────────────────────
// MOTOR CONFIG  (Y axis — telescopic fork arm)
// ─────────────────────────────────────────────────────────────
const int STEP_PIN = 25;
const int DIR_PIN  = 33;
const int EN_PIN   = 13;

const long  STEPS_PER_SIDE = 1780;  // tested setting for 300 mm center-to-center arm travel
const long  HOME_POSITION  = 0;
const long  MIN_POSITION   = -STEPS_PER_SIDE;
const long  MAX_POSITION   =  STEPS_PER_SIDE;

// 1273 steps = 75mm rack travel → 16.97 steps/mm
const float STEPS_PER_MM  = 16.97f;

const float ACCELERATION   = 7000.0;

// ─────────────────────────────────────────────────────────────
// HOMING / PROBING CONFIG
// ─────────────────────────────────────────────────────────────
// Limit switch: Normally Open (NO), one terminal to GPIO13, other to GND
// No external pull-up or RC filter — using ESP32 internal pull-up instead,
// with software debounce replacing the RC filter that was removed.
const int  LIMIT_PIN          = 32;
const bool LIMIT_TRIGGERED_STATE = LOW;   // NO switch closed = shorted to GND = LOW

// Payload IR sensor on GPIO16
const int IR_SENSOR_PIN = 16;
const bool IR_SENSOR_ACTIVE_STATE = LOW;  // Change to LOW if your module is active-low
const unsigned long IR_DEBOUNCE_MS = 150;
bool payloadDetected = false;

// Software debounce — requires this many consecutive LOW readings in a
// row before accepting the trigger as real, filtering out contact bounce
const int DEBOUNCE_COUNT = 5;    // ~5 loop iterations of confirmed contact
int debounceCounter = 0;

// Direction the arm must travel to reach the limiter/switch.
// Set to match your mechanical layout — switch is mounted on the
// side that gets hit when retracting (per your Figure 2.15/2.16).
const int  HOMING_DIRECTION = -1;   // -1 = toward MIN_POSITION (retract), +1 = toward MAX_POSITION

// Homing speeds — slower than normal operation for a gentle, repeatable stop
const float HOMING_SPEED         = 400.0;   // steps/s while searching for switch
const float HOMING_BACKOFF_SPEED = 300.0;   // steps/s while backing off

// Steps to back off after the switch triggers (release the lever, reduce wear)
const long HOMING_BACKOFF_STEPS = 100;    // ~5.9mm at 16.97 steps/mm

// Reference position to assign the moment the switch triggers.
// This is a MECHANICAL constant — measure the physical distance from
// the limiter contact point to your intended MIN_POSITION (fully retracted)
// and convert to steps. Start at 0 and adjust after your first homing test.-1640
const long HOMING_REFERENCE_POSITION = -1810;  // tested homing reference; no step skipping

// Homing state machine
enum HomingState { HOMING_IDLE, HOMING_SEEKING, HOMING_BACKOFF, HOMING_TO_CENTER, HOMING_DONE };
HomingState homingState = HOMING_IDLE;
bool systemHomed = false;

float currentSpeed    = 1000.0;
long  currentSoftZone = 92;
const float SOFT_ZONE_SPEED = 120.0;

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
float lastSpeedLimit = -1.0;

// ─────────────────────────────────────────────────────────────
// ARM <-> TOWER LINK  (ASRSCommunication library)
//
// PRIMARY: ESP-NOW — no extra wiring, shares the same radio
//          already used for the rack-slot receiver above.
// BACKUP:  UART — GPIO17(Tx)/GPIO18(Rx), 9600 baud, used only
//          if ESP-NOW pairing/link proves unreliable.
//
// Flip USE_ESPNOW_FOR_TOWER to false to fall back to UART
// without touching any other code — every call below goes
// through activeMaster(), which picks the right transport.
// ─────────────────────────────────────────────────────────────
bool USE_ESPNOW_FOR_TOWER = true;

static constexpr uint8_t  ESPNOW_TOWER_CHANNEL = 1;   // must match WiFi.softAP() channel
static constexpr uint32_t ESPNOW_PAIRING_TIMEOUT_MS = 10000;

ASRS_Comm_ESPNow        towerEspNowComm;
ASRS_Master              masterEspNow(towerEspNowComm);
ASRS_ESPNow_MasterSession towerEspNowSession(towerEspNowComm);

static constexpr int8_t  ASRS_UART_RX_PIN = 18;
static constexpr int8_t  ASRS_UART_TX_PIN = 17;
static constexpr uint32_t ASRS_UART_BAUD  = 9600;

ASRS_Comm_UART towerUartComm(Serial1);
ASRS_Master     masterUart(towerUartComm);

ASRS_Master &activeMaster() {
  return USE_ESPNOW_FOR_TOWER ? masterEspNow : masterUart;
}

// Latest known Tower status, updated non-blocking from loop().
// The web UI's /towerstatus endpoint reads these directly instead
// of blocking the whole server while waiting for a Tower reply.
String towerStatusText    = "Idle";
String towerLastErrorText = "";
bool   towerXRight = false, towerXLeft = false;
bool   towerZTop   = false, towerZBtm  = false;
bool   towerLinkReady = false;   // ESP-NOW: paired; UART: always true once begun

// Captures the ONE-SHOT terminal result of an operation (Done/Error)
// the instant it arrives — towerStatusText gets overwritten to "Idle"
// on the very next loop tick once operationActive() clears, so the
// startup sequence below reads this instead to avoid missing it.
enum OperationResult { OP_RESULT_NONE, OP_RESULT_DONE, OP_RESULT_ERROR };
OperationResult lastTowerOpResult = OP_RESULT_NONE;

// One-shot "Done" / "Error: ..." latch for the combined system operation
// status badge (separate from lastTowerOpResult, which the startup
// sequence consumes for its own homing state machine). Cleared whenever
// a new Tower or Y-axis command is dispatched, and consumed the next
// time computeOverallStatus() is polled while nothing is busy.
String lastOverallResult = "";

// When non-empty, takes priority over the Busy/Idle auto-detection in
// computeOverallStatus() — set by longer-running workflows (e.g. the
// Pick/Place Sequencer) that need to report their own sub-phase, such
// as "Moving X/Z", "Picking", "Placing", "Done Picking", "Done Placing".
String activeWorkflowStatus = "";

// ─────────────────────────────────────────────────────────────
// PICK / PLACE SEQUENCER — state
//
// Runs as a non-blocking state machine (advanced every loop() tick by
// updatePickPlaceSequencer()), the same pattern as updateTowerLink()
// and updateSystemSequence(). handlePickPlace() only validates the
// request and kicks the sequence off; it never blocks waiting for
// the Tower.
// ─────────────────────────────────────────────────────────────
enum PickPlaceStage {
  PP_IDLE,              // no pick/place request in progress
  PP_WAITING_TOWER,     // travel command sent, waiting for Tower Done/Error
  PP_RUNNING_PROTOCOL,  // Tower arrived — running the pick/place protocol
  PP_DONE,              // finished successfully (one-shot, until next request)
  PP_ERROR              // finished with an error (one-shot, until next request)
};

PickPlaceStage ppStage    = PP_IDLE;
String         ppDecision = "";   // "pick" or "place" — fixed for the whole process, once validated
float          ppTargetX  = 0.0;
float          ppTargetY  = 0.0;
float          ppTargetZ  = 0.0;  // already adjusted ±30mm for the fork clearance

// Sub-steps within PP_RUNNING_PROTOCOL — X stays stationary throughout.
enum PickPlaceProtocolStage {
  PROTOCOL_EXTEND_Y,    // arm extending (Y) to the desired coordinate
  PROTOCOL_MOVE_Z,      // Tower moving Z ±60mm (pick: up / place: down)
  PROTOCOL_RETRACT_Y    // arm retracting (Y) back to yHome = 0
};
PickPlaceProtocolStage ppProtocolStage   = PROTOCOL_EXTEND_Y;
bool                   ppProtocolStarted = false;   // guards one-time dispatch per sub-step

// ─────────────────────────────────────────────────────────────
// SYSTEM STARTUP SEQUENCE
//
// Stage 1 "Link Check" now BLOCKS Stage 2 — homing does not start
// until BOTH links are confirmed, since this project requires the
// Rack link at all times, same as the Tower:
//   Tower link  -> REQUIRED  (Slave Device 1)
//   Rack link   -> REQUIRED  (Slave Device 2) — no timeout bypass;
//                  the sequence waits indefinitely for at least
//                  one slot-status packet from the Rack.
//
// Stage 2 "Homing" is strictly sequential:
//   LINK_CHECK -> HOMING_Y -> WAITING_TOWER_LINK -> HOMING_TOWER -> READY
//                                                                -> ERROR
// ─────────────────────────────────────────────────────────────
enum SystemStage {
  STAGE_LINK_CHECK,           // waiting for BOTH Tower pairing AND Rack slot data
  STAGE_HOMING_Y,             // Y-axis probing in progress
  STAGE_WAITING_TOWER_LINK,   // Y done, confirming Tower link before sending homing
  STAGE_HOMING_TOWER,         // Tower homing command sent, waiting for Done/Error
  STAGE_READY,                // Both axes homed successfully — Idle, ready for pick-and-place
  STAGE_ERROR                 // Tower homing failed or timed out — auto-retries, see systemErrorMessage
};

SystemStage systemStage = STAGE_LINK_CHECK;
String      systemErrorMessage = "";

const uint32_t TOWER_HOMING_TIMEOUT_MS      = 60000;  // safety limit if Tower never responds
const uint32_t TOWER_HOMING_RETRY_MS        = 1000;   // retry interval while waiting to send
const uint32_t TOWER_HOMING_ERROR_RETRY_MS  = 5000;   // re-attempt homing this often while in STAGE_ERROR
uint32_t towerHomingStartMs   = 0;
uint32_t lastHomingSendTryMs  = 0;
uint32_t lastErrorRetryMs     = 0;

// ─────────────────────────────────────────────────────────────
// DYNAMIC SOFT ZONE
// ─────────────────────────────────────────────────────────────
long calcSoftZone(float speed) {
  long sz = (long)((speed * speed) / (2.0f * ACCELERATION) * 1.3f);
  return max(sz, 50L);
}

// ─────────────────────────────────────────────────────────────
// WEB HANDLERS
// ─────────────────────────────────────────────────────────────
void handleRoot() {
  server.send(200, "text/html; charset=utf-8", webpage);
}

// Serve the Advance / detailed status & manual control subpage
void handleAdvance() {
  server.send(200, "text/html; charset=utf-8", webpageAdvance);
}

void handleCommand() {
  String cmd = server.arg("c");
  cmd.trim();
  processCommand(cmd);
  server.send(200, "text/plain", "OK");
}

void handlePosition() {
  long  steps = stepper.currentPosition();
  float mm    = (float)steps / STEPS_PER_MM;
  String json = "{\"steps\":";
  json += steps;
  json += ",\"mm\":";
  json += String(mm, 2);
  json += ",\"homed\":";
  json += (systemHomed ? "true" : "false");
  json += ",\"payloadDetected\":";
  json += (payloadDetected ? "true" : "false");
  json += ",\"x\":";
  json += String(targetX, 1);
  json += ",\"z\":";
  json += String(targetZ, 1);
  json += "}";
  server.send(200, "application/json", json);
}

void handleSpeed() {
  if (server.hasArg("v")) {
    float s = server.arg("v").toFloat();
    if (s < 200)  s = 200;
    if (s > 2500) s = 2500;
    currentSpeed    = s;
    currentSoftZone = calcSoftZone(s);
    lastSpeedLimit  = -1.0;
    stepper.setMaxSpeed(s);
    Serial.print("SPEED: "); Serial.print(s);
    Serial.print("  SOFT_ZONE: "); Serial.println(currentSoftZone);
  }
  server.send(200, "text/plain", "OK");
}

// ── /tower — dispatch X/Z travel or home command to Tower ──
void handleTower() {
  ASRS_Master &m = activeMaster();

  if (ppStage == PP_WAITING_TOWER || ppStage == PP_RUNNING_PROTOCOL) {
    server.send(200, "text/plain", "BUSY - Pick/Place sequence in progress");
    return;
  }

  if (!towerLinkReady) {
    server.send(200, "text/plain", "NOT READY - Tower link not paired/connected yet");
    return;
  }

  if (m.operationActive()) {
    server.send(200, "text/plain", "BUSY - Tower operation already active");
    return;
  }

  // HOME command
  if (server.hasArg("home")) {
    if (m.sendHomingCommand(true, true)) {
      targetX = 500.0;
      targetZ = 400.0;
      towerStatusText = "Busy";
      lastOverallResult = "";
      Serial.println("TOWER: sendHomingCommand(true, true) accepted");
      server.send(200, "text/plain", "OK");
    } else {
      Serial.print("TOWER: homing NOT accepted: ");
      Serial.println(asrsErrorName(m.lastError()));
      server.send(200, "text/plain", "FAILED: " + String(asrsErrorName(m.lastError())));
    }
    return;
  }

  // Travel command
  if (server.hasArg("x") && server.hasArg("z")) {
    int32_t reqX = (int32_t)server.arg("x").toFloat();
    int32_t reqZ = (int32_t)server.arg("z").toFloat();

    if (m.sendTravelCommand(reqX, reqZ)) {
      targetX = reqX;
      targetZ = reqZ;
      towerStatusText = "Busy";
      lastOverallResult = "";
      Serial.print("TOWER: sendTravelCommand("); Serial.print(reqX);
      Serial.print(", "); Serial.print(reqZ); Serial.println(") accepted");
      server.send(200, "text/plain", "OK");
    } else {
      Serial.print("TOWER: move NOT accepted: ");
      Serial.println(asrsErrorName(m.lastError()));
      server.send(200, "text/plain", "FAILED: " + String(asrsErrorName(m.lastError())));
    }
    return;
  }

  server.send(200, "text/plain", "OK");
}

// ── /towerstatus — report the latest status tracked by updateTowerLink() ──
// Non-blocking: reads cached values instead of talking to the Tower here,
// so the web request never stalls waiting for a reply.
// ── /retryhoming — resume the startup sequence after an error ──
void handleRetryHoming() {
  if (systemStage != STAGE_ERROR) {
    server.send(200, "text/plain", "Not in an error state, nothing to retry");
    return;
  }
  Serial.println("SEQUENCE: manual retry requested via web UI");
  systemErrorMessage = "";
  systemStage = STAGE_WAITING_TOWER_LINK;
  lastHomingSendTryMs = 0;
  server.send(200, "text/plain", "OK");
}

// ── Combined system operation status (Idle / Busy / Moving.. / Homing.. /
// Probing.. / Picking / Placing / Done.. / Error..) ──────────────────
// activeWorkflowStatus (set by longer-running workflows such as the
// Pick/Place Sequencer) takes priority when present; otherwise this
// auto-infers Busy/Idle from the Y-axis stepper and Tower status, and
// surfaces the one-shot Done/Error latch from the last Tower operation.
String computeOverallStatus() {
  if (systemStage == STAGE_ERROR) return "Error: " + systemErrorMessage;

  if (activeWorkflowStatus.length() > 0) {
    String s = activeWorkflowStatus;
    if (s.startsWith("Done") || s.startsWith("Error")) {
      activeWorkflowStatus = "";   // one-shot — consumed on this poll
    }
    return s;
  }

  bool armBusy   = (stepper.distanceToGo() != 0);
  bool towerBusy = (towerStatusText == "Busy");
  if (armBusy || towerBusy) {
    lastOverallResult = "";   // superseded by a newly-active operation
    return "Busy";
  }

  if (lastOverallResult.length() > 0) {
    String result = lastOverallResult;
    lastOverallResult = "";   // one-shot — consumed on this poll
    return result;
  }

  return "Idle";
}

void handleTowerStatus() {
  const char* stageNames[] = {
    "Link Check", "Homing Y", "Waiting for Tower Link", "Homing Tower", "Ready", "Error"
  };

  String json = "{\"status\":\"";
  json += towerLinkReady ? towerStatusText : "Not Paired";
  json += "\",\"xRight\":";
  json += (towerXRight ? "true" : "false");
  json += ",\"xLeft\":";
  json += (towerXLeft ? "true" : "false");
  json += ",\"zTop\":";
  json += (towerZTop ? "true" : "false");
  json += ",\"zBtm\":";
  json += (towerZBtm ? "true" : "false");
  json += ",\"linkType\":\"";
  json += (USE_ESPNOW_FOR_TOWER ? "ESP-NOW" : "UART");
  json += "\",\"systemStage\":\"";
  json += stageNames[systemStage];
  json += "\",\"systemError\":\"";
  json += systemErrorMessage;
  json += "\",\"opStatus\":\"";
  json += computeOverallStatus();
  json += "\",\"yHomed\":";
  json += (systemHomed ? "true" : "false");
  // Tower (X/Z) is considered homed once the startup sequence has reached
  // STAGE_READY at least once — there's no separate per-axis "homed" flag
  // on the Tower side, only this one-shot startup state machine.
  json += ",\"towerHomed\":";
  json += ((systemStage == STAGE_READY) ? "true" : "false");
  json += ",\"rackLinkReady\":";
  json += (slotDataReceived ? "true" : "false");
  json += ",\"towerLinkReady\":";
  json += (towerLinkReady ? "true" : "false");
  json += "}";
  server.send(200, "application/json", json);
}

// ── /slots — latest ESP-NOW rack-slot message ────────────────
void handleSlots() {
  String json = "{\"received\":";
  json += (slotDataReceived ? "true" : "false");
  json += ",\"counter\":";
  json += String(slotMessage.counter);
  json += ",\"occupied\":[";
  for (int i = 0; i < 4; i++) {
    json += slotMessage.slotOccupied[i] ? "true" : "false";
    if (i < 3) json += ',';
  }
  json += "],\"labels\":[";
  for (int i = 0; i < 4; i++) {
    json += "\"" + rackSlotLabelFor(i + 1) + "\"";
    if (i < 3) json += ',';
  }
  json += "]}";
  server.send(200, "application/json", json);
}

// ── /rackconfig — teach/read the rack slot grid (Advance panel) ──
// With x0,y0,z0,drow,dcol,m,n args: sets the config (SET button).
// With no args: just reports the current config (page load / refresh).
// Either way, responds with the current config plus the full computed
// slot matrix (mn coding notation + alphabet-number physical label).
void handleRackConfig() {
  if (server.hasArg("m") && server.hasArg("n")) {
    rackX0   = server.arg("x0").toFloat();
    rackY0   = server.arg("y0").toFloat();
    rackZ0   = server.arg("z0").toFloat();
    rackDRow = server.arg("drow").toFloat();
    rackDCol = server.arg("dcol").toFloat();
    rackM    = server.arg("m").toInt();
    rackN    = server.arg("n").toInt();

    if (rackM < 1) rackM = 1;
    if (rackN < 1) rackN = 1;
    if (rackM > MAX_RACK_ROWS) rackM = MAX_RACK_ROWS;
    if (rackN > MAX_RACK_COLS) rackN = MAX_RACK_COLS;

    rackConfigured = true;

    Serial.println("RACK CONFIG SET: X0=" + String(rackX0) + " Y0=" + String(rackY0) +
                    " Z0=" + String(rackZ0) + " dRow=" + String(rackDRow) +
                    " dCol=" + String(rackDCol) + " m=" + String(rackM) +
                    " n=" + String(rackN));
  }

  String json = "{\"configured\":";
  json += (rackConfigured ? "true" : "false");
  json += ",\"x0\":" + String(rackX0, 2);
  json += ",\"y0\":" + String(rackY0, 2);
  json += ",\"z0\":" + String(rackZ0, 2);
  json += ",\"drow\":" + String(rackDRow, 2);
  json += ",\"dcol\":" + String(rackDCol, 2);
  json += ",\"m\":" + String(rackM);
  json += ",\"n\":" + String(rackN);
  json += ",\"slots\":[";
  bool first = true;
  for (int i = 1; i <= rackM; i++) {
    for (int j = 1; j <= rackN; j++) {
      float x, y, z; String label;
      if (!getRackSlot(i, j, x, y, z, label)) continue;
      if (!first) json += ",";
      first = false;
      json += "{\"row\":" + String(i) + ",\"col\":" + String(j) +
              ",\"mn\":\"" + String(i) + String(j) + "\"" +
              ",\"label\":\"" + label + "\"" +
              ",\"x\":" + String(x, 2) + ",\"y\":" + String(y, 2) +
              ",\"z\":" + String(z, 2) + "}";
    }
  }
  json += "]}";
  server.send(200, "application/json", json);
}

// ─────────────────────────────────────────────────────────────
// SOFT LIMIT
// ─────────────────────────────────────────────────────────────
void updateSoftLimits() {
  long  pos        = stepper.currentPosition();
  float speedLimit = currentSpeed;

  if (pos < (MIN_POSITION + currentSoftZone)) {
    float f = (float)(pos - MIN_POSITION) / (float)currentSoftZone;
    if (f < 0) f = 0; if (f > 1) f = 1;
    speedLimit = SOFT_ZONE_SPEED + f * (currentSpeed - SOFT_ZONE_SPEED);
  }
  else if (pos > (MAX_POSITION - currentSoftZone)) {
    float f = (float)(MAX_POSITION - pos) / (float)currentSoftZone;
    if (f < 0) f = 0; if (f > 1) f = 1;
    speedLimit = SOFT_ZONE_SPEED + f * (currentSpeed - SOFT_ZONE_SPEED);
  }

  if (fabs(speedLimit - lastSpeedLimit) > 1.0) {
    stepper.setMaxSpeed(speedLimit);
    lastSpeedLimit = speedLimit;
  }
}

// ─────────────────────────────────────────────────────────────
// ARM <-> TOWER LINK  (non-blocking, called every loop() iteration)
//
// ESP-NOW path: must call towerEspNowSession.update() every tick
// to maintain pairing/heartbeats — this is required by the library.
// UART path: no session object, just poll status directly.
//
// While a travel/homing command is active, poll readOperationStatus()
// — non-blocking, it just checks if a reply has arrived yet.
// While idle, periodically poll limit switches (throttled to 1/s).
// ─────────────────────────────────────────────────────────────
void updateTowerLink() {
  if (USE_ESPNOW_FOR_TOWER) {
    towerEspNowSession.update();   // required every loop tick for ESP-NOW
    towerLinkReady = towerEspNowSession.connected();
  } else {
    towerLinkReady = true;   // UART has no pairing handshake
  }

  if (!towerLinkReady) {
    towerStatusText = "Not Paired";
    return;
  }

  ASRS_Master &m = activeMaster();

  if (m.operationActive()) {
    ASRS_OperationStatus status;
    if (m.readOperationStatus(status)) {
      if (USE_ESPNOW_FOR_TOWER) towerEspNowSession.recordPeerActivity();
      towerStatusText = asrsStatusName(status.status);

      if (status.status == ASRS_STATUS_DONE) {
        lastTowerOpResult = OP_RESULT_DONE;
        lastOverallResult = "Done";
        Serial.println("TOWER: operation DONE");
      } else if (status.status == ASRS_STATUS_ERROR) {
        lastTowerOpResult = OP_RESULT_ERROR;
        towerLastErrorText = asrsErrorName(status.error);
        lastOverallResult = "Error: " + towerLastErrorText;
        Serial.print("TOWER: operation ERROR: ");
        Serial.println(towerLastErrorText);
      }
    }
    return;
  }

  towerStatusText = "Idle";

  static unsigned long lastLimitPollMs = 0;
  if (millis() - lastLimitPollMs >= 1000) {
    lastLimitPollMs = millis();

    ASRS_LimitSwitches limits;
    if (m.requestLimitSwitches(limits)) {
      if (USE_ESPNOW_FOR_TOWER) towerEspNowSession.recordPeerActivity();
      towerXRight = limits.xMaximum;
      towerXLeft  = limits.xMinimum;
      towerZTop   = limits.zMaximum;
      towerZBtm   = limits.zMinimum;
    }
  }
}

// ─────────────────────────────────────────────────────────────
// SYSTEM STARTUP SEQUENCE  (call every loop() iteration)
//
// HOMING_Y  ->  WAITING_TOWER_LINK  ->  HOMING_TOWER  ->  READY
//                                                      ->  ERROR
//
// The Tower's own firmware is the only thing that actually knows
// if something is blocking its path — this state machine can only
// react to what it reports back: an explicit ASRS_ERROR, or a
// timeout if it never finishes at all. Either one surfaces to the
// UI as STAGE_ERROR with a message telling the user to physically
// check the Tower. STAGE_ERROR is not permanent — it auto-retries
// homing every TOWER_HOMING_ERROR_RETRY_MS, so a one-off timing or
// link hiccup clears itself without any user action.
// ─────────────────────────────────────────────────────────────
void updateSystemSequence() {
  switch (systemStage) {

    case STAGE_LINK_CHECK: {
      if (towerLinkReady && slotDataReceived) {
        Serial.println("SEQUENCE: Both Tower and Rack links confirmed. Starting Y-axis homing...");
        startHoming();
        systemStage = STAGE_HOMING_Y;
      }
      break;
    }

    case STAGE_HOMING_Y:
      if (systemHomed) {
        systemStage = STAGE_WAITING_TOWER_LINK;
        Serial.println("SEQUENCE: Y-axis homed. Waiting for Tower link...");
      }
      break;

    case STAGE_WAITING_TOWER_LINK:
      if (towerLinkReady && millis() - lastHomingSendTryMs >= TOWER_HOMING_RETRY_MS) {
        lastHomingSendTryMs = millis();
        ASRS_Master &m = activeMaster();

        if (!m.operationActive()) {
          if (m.sendHomingCommand(true, true)) {
            Serial.println("SEQUENCE: Tower homing command sent, auto-triggered");
            towerHomingStartMs = millis();
            systemStage = STAGE_HOMING_TOWER;
          } else {
            Serial.print("SEQUENCE: Tower homing not yet accepted, retrying: ");
            Serial.println(asrsErrorName(m.lastError()));
            // stays in this stage, retries every TOWER_HOMING_RETRY_MS
          }
        }
      }
      break;

    case STAGE_HOMING_TOWER:
      if (lastTowerOpResult == OP_RESULT_DONE) {
        lastTowerOpResult = OP_RESULT_NONE;
        systemStage = STAGE_READY;
        Serial.println("SEQUENCE: Tower homed successfully. System READY.");
      }
      else if (lastTowerOpResult == OP_RESULT_ERROR) {
        lastTowerOpResult = OP_RESULT_NONE;
        systemStage = STAGE_ERROR;
        lastErrorRetryMs = millis();
        systemErrorMessage = "Tower homing failed: " + towerLastErrorText +
                              " -- please check the Tower physically.";
        Serial.println("SEQUENCE ERROR: " + systemErrorMessage);
      }
      else if (millis() - towerHomingStartMs > TOWER_HOMING_TIMEOUT_MS) {
        systemStage = STAGE_ERROR;
        lastErrorRetryMs = millis();
        systemErrorMessage = "Tower homing timed out -- please check the Tower physically.";
        Serial.println("SEQUENCE ERROR: " + systemErrorMessage);
      }
      break;

    // Not a dead end — automatically re-attempts homing every
    // TOWER_HOMING_ERROR_RETRY_MS instead of latching forever. If the
    // Tower is genuinely stuck, this simply keeps retrying (and the UI
    // keeps showing the last error in between attempts); once the real
    // cause clears, the very next retry takes the system to STAGE_READY
    // with no user action needed.
    case STAGE_ERROR:
      if (millis() - lastErrorRetryMs >= TOWER_HOMING_ERROR_RETRY_MS) {
        lastErrorRetryMs = millis();
        Serial.println("SEQUENCE: auto-retrying Tower homing after error");
        systemErrorMessage = "";
        systemStage = STAGE_WAITING_TOWER_LINK;
        lastHomingSendTryMs = 0;
      }
      break;

    case STAGE_READY:
    default:
      break;   // terminal state, no auto action
  }
}

// ─────────────────────────────────────────────────────────────
// PICK / PLACE SEQUENCER MODULE
//
// Ties together pick_place_checker(), the Tower X/Z travel command,
// and the pick/place protocol into one non-blocking workflow:
//
//   1. handlePickPlace() validates the request — re-reads
//      pick_place_checker(armPayload, rackPayload) and compares it
//      against what the user pressed (mode=pick/place). On a mismatch
//      it rejects with an INVALID message and nothing moves. On a
//      match, the decision is locked into ppDecision for the rest of
//      the process, Z is adjusted (-30mm pick / +30mm place), the
//      result is stored as ppTargetX/Y/Z, and the Tower travel command
//      is dispatched.
//   2. updatePickPlaceSequencer() runs every loop() tick — waits
//      (non-blocking) for the Tower to report Done/Error, then runs
//      the pick/place protocol (runPickPlaceProtocol(): extend arm Y,
//      move Tower Z ±60mm with X stationary, retract arm to yHome),
//      and reports "Done Picking"/"Done Placing" (or an Error) to the
//      overall System Operation Status via activeWorkflowStatus.
// ─────────────────────────────────────────────────────────────

// ── /pickplace?mode=pick|place&slot=1..4 ──
// Coordinates come from the taught Rack Slot Settings (Advance panel) —
// the client only sends which physical slot (1..4) and pick vs place.
// Uses the same physical-slot -> (row, col) mapping as rackSlotLabelFor()
// so the slot the arm actually moves to always matches the on-screen
// A1/B1/A2/B2 label.
void handlePickPlace() {
  if (ppStage == PP_WAITING_TOWER || ppStage == PP_RUNNING_PROTOCOL) {
    server.send(200, "text/plain", "BUSY - pick/place already in progress");
    return;
  }

  String mode = server.arg("mode");
  mode.trim();
  mode.toLowerCase();

  if (mode != "pick" && mode != "place") {
    server.send(200, "text/plain", "INVALID: mode must be 'pick' or 'place'");
    return;
  }

  if (!server.hasArg("slot")) {
    server.send(200, "text/plain", "INVALID: missing Slot");
    return;
  }

  int slot = server.arg("slot").toInt();   // 1..4
  if (slot < 1 || slot > 4) {
    server.send(200, "text/plain", "INVALID: slot must be 1-4");
    return;
  }

  if (!rackConfigured) {
    server.send(200, "text/plain",
      "INVALID: rack not configured yet - set Rack Slot Settings in the Advance page first");
    return;
  }

  int row = ((slot - 1) / rackN) + 1;
  int col = ((slot - 1) % rackN) + 1;
  float x, y, z; String slotLabel;
  if (!getRackSlot(row, col, x, y, z, slotLabel)) {
    server.send(200, "text/plain", "INVALID: slot " + String(slot) + " is outside the configured rack size");
    return;
  }

  // ── Validate against the physical sensors — this is the gate ──
  bool   armPayload    = payloadDetected;
  bool   rackPayload   = slotMessage.slotOccupied[slot - 1];
  String checkerResult = pick_place_checker(armPayload, rackPayload);

  if (checkerResult != mode) {
    server.send(200, "text/plain",
      "INVALID: sensors say '" + checkerResult + "', not '" + mode + "' - request rejected");
    return;
  }

  // ── Decision confirmed — fixed for the rest of this process ──
  ppDecision = checkerResult;

  ASRS_Master &m = activeMaster();
  if (!towerLinkReady) {
    server.send(200, "text/plain", "NOT READY - Tower link not paired/connected yet");
    return;
  }
  if (m.operationActive()) {
    server.send(200, "text/plain", "BUSY - Tower operation already active");
    return;
  }

  // fork clearance for pick / place (apply after the taught rack coordinate)
  z += (ppDecision == "pick") ? -30.0 : 30.0;

  ppTargetX = x;
  ppTargetY = y;
  ppTargetZ = z;

  if (m.sendTravelCommand((int32_t)ppTargetX, (int32_t)ppTargetZ)) {
    targetX = ppTargetX;
    targetZ = ppTargetZ;
    towerStatusText      = "Busy";
    lastOverallResult    = "";
    lastTowerOpResult    = OP_RESULT_NONE;   // discard any stale Done/Error left by an earlier, unrelated Tower move
    activeWorkflowStatus = "Moving X/Z";
    ppProtocolStage      = PROTOCOL_EXTEND_Y;
    ppProtocolStarted    = false;
    ppStage              = PP_WAITING_TOWER;
    Serial.println("PICK/PLACE: " + ppDecision + " slot " + slotLabel + " confirmed, Tower moving to X=" +
                    String(ppTargetX) + " Z=" + String(ppTargetZ));
    server.send(200, "text/plain",
      ppDecision + " " + slotLabel + " confirmed - Tower moving to X=" + String(ppTargetX) + " Z=" + String(ppTargetZ));
  } else {
    ppStage = PP_ERROR;
    activeWorkflowStatus = "Error: " + String(asrsErrorName(m.lastError()));
    server.send(200, "text/plain", "FAILED: " + String(asrsErrorName(m.lastError())));
  }
}

// ── Pick / Place protocol ───────────────────────────────────────
// X stays stationary throughout — only Y (arm) and Z (Tower) move.
//
// PICK:  1) extend arm (Y) to ppTargetY   2) Tower Z +60mm (up)
//        3) retract arm to yHome (0)      4) done
// PLACE: 1) extend arm (Y) to ppTargetY   2) Tower Z -60mm (down)
//        3) retract arm to yHome (0)      4) done
//
// Non-blocking — call every loop() tick until it returns true.
bool runPickPlaceProtocol(const String &decision) {
  switch (ppProtocolStage) {

    case PROTOCOL_EXTEND_Y:
      if (!ppProtocolStarted) {
        ppProtocolStarted = true;
        moveToMM(ppTargetY);
        Serial.println("PICK/PLACE PROTOCOL: extending arm (Y) to " + String(ppTargetY) + " mm");
      }
      if (stepper.distanceToGo() == 0) {
        ppProtocolStage   = PROTOCOL_MOVE_Z;
        ppProtocolStarted = false;
      }
      break;

    case PROTOCOL_MOVE_Z: {
      if (!ppProtocolStarted) {
        ppProtocolStarted = true;

        float newZ = ppTargetZ + (decision == "pick" ? 60.0 : -60.0);
        ASRS_Master &m = activeMaster();
        if (m.sendTravelCommand((int32_t)ppTargetX, (int32_t)newZ)) {
          ppTargetZ         = newZ;   // X unchanged — Tower stays stationary on X
          targetX           = ppTargetX;
          targetZ           = newZ;
          towerStatusText   = "Busy";
          lastOverallResult = "";
          Serial.println("PICK/PLACE PROTOCOL: Tower Z " +
                          String(decision == "pick" ? "+60mm (up)" : "-60mm (down)") +
                          ", X stationary at " + String(ppTargetX));
        } else {
          Serial.print("PICK/PLACE PROTOCOL: Z move NOT accepted: ");
          Serial.println(asrsErrorName(m.lastError()));
          activeWorkflowStatus = "Error: " + String(asrsErrorName(m.lastError()));
          ppStage = PP_ERROR;
          return false;
        }
      }

      if (lastTowerOpResult == OP_RESULT_DONE) {
        lastTowerOpResult = OP_RESULT_NONE;
        ppProtocolStage    = PROTOCOL_RETRACT_Y;
        ppProtocolStarted  = false;
      } else if (lastTowerOpResult == OP_RESULT_ERROR) {
        lastTowerOpResult    = OP_RESULT_NONE;
        activeWorkflowStatus = "Error: " + towerLastErrorText;
        ppStage              = PP_ERROR;
      }
      break;
    }

    case PROTOCOL_RETRACT_Y:
      if (!ppProtocolStarted) {
        ppProtocolStarted = true;
        moveHome();   // yHome = 0
        Serial.println("PICK/PLACE PROTOCOL: retracting arm (Y) to home");
      }
      if (stepper.distanceToGo() == 0) {
        ppProtocolStage   = PROTOCOL_EXTEND_Y;   // reset ready for the next request
        ppProtocolStarted = false;
        return true;   // protocol complete
      }
      break;
  }

  return false;
}

// Call every loop() iteration
void updatePickPlaceSequencer() {
  switch (ppStage) {

    case PP_WAITING_TOWER:
      if (lastTowerOpResult == OP_RESULT_DONE) {
        lastTowerOpResult    = OP_RESULT_NONE;
        activeWorkflowStatus = (ppDecision == "pick") ? "Picking" : "Placing";
        ppStage              = PP_RUNNING_PROTOCOL;
      } else if (lastTowerOpResult == OP_RESULT_ERROR) {
        lastTowerOpResult    = OP_RESULT_NONE;
        activeWorkflowStatus = "Error: " + towerLastErrorText;
        ppStage              = PP_ERROR;
      }
      break;

    case PP_RUNNING_PROTOCOL:
      if (runPickPlaceProtocol(ppDecision)) {
        activeWorkflowStatus = (ppDecision == "pick") ? "Done Picking" : "Done Placing";
        ppStage              = PP_DONE;
        Serial.println("PICK/PLACE: " + activeWorkflowStatus);
      }
      break;

    case PP_IDLE:
    case PP_DONE:
    case PP_ERROR:
    default:
      break;   // waiting for the next /pickplace request
  }
}

// ─────────────────────────────────────────────────────────────
// HOMING / PROBING ROUTINE
// Runs once at boot, like a 3D printer's G28 homing cycle:
//   1. Move toward the limit switch at reduced speed (unknown start position)
//   2. Stop the instant the switch triggers
//   3. Set that point as the reference position
//   4. Back off slightly to release the switch lever (reduces wear)
//   5. Move to the true HOME_POSITION (centre) before pick-and-place starts
// ─────────────────────────────────────────────────────────────
bool isLimitTriggered() {
  // Raw pin read — noisy right at the moment of contact due to
  // mechanical bounce (no RC filter to smooth this in hardware anymore)
  bool rawTriggered = (digitalRead(LIMIT_PIN) == LIMIT_TRIGGERED_STATE);

  if (rawTriggered) {
    debounceCounter++;
  } else {
    debounceCounter = 0;   // any glitch back to open resets the count
  }

  // Only accept as a real trigger once we've seen DEBOUNCE_COUNT
  // consecutive confirmed closures — filters out bounce spikes
  return (debounceCounter >= DEBOUNCE_COUNT);
}

void startHoming() {
  Serial.println("HOMING: starting probe sequence...");
  systemHomed = false;
  debounceCounter = 0;   // reset so a stale count can't cause a false trigger
  homingState = HOMING_SEEKING;

  // Drive at constant speed toward the switch — runSpeed() moves the
  // motor at a fixed rate with NO target, unlike moveTo()/run() which
  // need a destination. This is exactly how 3D printers probe: keep
  // stepping blindly until the physical switch says "stop".
  stepper.setMaxSpeed(HOMING_SPEED);
  stepper.setSpeed(HOMING_DIRECTION * HOMING_SPEED);
}

// Call this every loop() iteration while homingState != HOMING_DONE
void updateHoming() {
  switch (homingState) {

    case HOMING_SEEKING:
      if (isLimitTriggered()) {
        // Switch just triggered — stop immediately, no deceleration ramp,
        // to keep the stop point as repeatable as possible
        stepper.setSpeed(0);
        stepper.stop();
        stepper.setCurrentPosition(HOMING_REFERENCE_POSITION);

        Serial.println("HOMING: limit switch triggered, reference set");

        // Queue the back-off move (opposite direction, small distance)
        long backoffTarget = HOMING_REFERENCE_POSITION - (HOMING_DIRECTION * HOMING_BACKOFF_STEPS);
        stepper.setMaxSpeed(HOMING_BACKOFF_SPEED);
        stepper.moveTo(backoffTarget);
        homingState = HOMING_BACKOFF;
      } else {
        // Keep stepping toward the switch — runSpeed() must be called
        // every loop iteration to maintain constant-speed motion
        stepper.runSpeed();
      }
      break;

    case HOMING_BACKOFF:
      stepper.run();
      if (stepper.distanceToGo() == 0) {
        Serial.println("HOMING: backed off from switch, moving to centre");
        stepper.setMaxSpeed(currentSpeed);   // restore normal operating speed
        stepper.moveTo(HOME_POSITION);
        homingState = HOMING_TO_CENTER;
      }
      break;

    case HOMING_TO_CENTER:
      stepper.run();
      if (stepper.distanceToGo() == 0) {
        homingState = HOMING_DONE;
        systemHomed = true;
        lastSpeedLimit = currentSpeed;
        Serial.println("HOMING: complete — ready for pick-and-place");
      }
      break;

    default:
      break;
  }
}

// ─────────────────────────────────────────────────────────────
// PAYLOAD IR SENSOR
// ─────────────────────────────────────────────────────────────
bool readPayloadSensor() {
  static bool stableState = false;
  static bool lastRawState = false;
  static unsigned long lastChangeTime = 0;

  bool rawState = (digitalRead(IR_SENSOR_PIN) == IR_SENSOR_ACTIVE_STATE);

  if (rawState != lastRawState) {
    lastRawState = rawState;
    lastChangeTime = millis();
  }

  if ((millis() - lastChangeTime) >= IR_DEBOUNCE_MS) {
    stableState = rawState;
  }

  return stableState;
}

void updatePayloadSensor() {
  bool detected = readPayloadSensor();

  if (detected != payloadDetected) {
    payloadDetected = detected;
    if (payloadDetected) {
      Serial.println("PAYLOAD DETECTED");
    } else {
      Serial.println("PAYLOAD CLEARED");
    }
  }
}

// ─────────────────────────────────────────────────────────────
// PICK / PLACE CHECKER
// ─────────────────────────────────────────────────────────────
// armPayload  = payload presence at the arm  (e.g. payloadDetected)
// rackPayload = payload presence at the rack (e.g. slotMessage.slotOccupied[i])
String pick_place_checker(bool armPayload, bool rackPayload) {
  if (armPayload && !rackPayload)  return "place";
  if (!armPayload && rackPayload)  return "pick";
  return "invalid";
}

// ─────────────────────────────────────────────────────────────
// MOTOR FUNCTIONS
// ─────────────────────────────────────────────────────────────
void moveRight() { lastOverallResult = ""; stepper.moveTo(MAX_POSITION);  Serial.println("Y+ RIGHT"); }
void moveLeft()  { lastOverallResult = ""; stepper.moveTo(MIN_POSITION);  Serial.println("Y- LEFT");  }
void moveHome()  { lastOverallResult = ""; stepper.moveTo(HOME_POSITION); Serial.println("Y HOME");   }

void moveToMM(float mm) {
  long target = (long)(mm * STEPS_PER_MM);
  if (target > MAX_POSITION) target = MAX_POSITION;
  if (target < MIN_POSITION) target = MIN_POSITION;
  lastOverallResult = "";
  stepper.moveTo(target);
  Serial.print("Y MOVE "); Serial.print(mm); Serial.println(" mm");
}

void printStatus() {
  long  steps = stepper.currentPosition();
  float mm    = (float)steps / STEPS_PER_MM;
  Serial.print("Y steps="); Serial.print(steps);
  Serial.print("  mm=");    Serial.print(mm, 1);
  Serial.print("  X=");     Serial.print(targetX);
  Serial.print("  Z=");     Serial.print(targetZ);
  Serial.print("  payload="); Serial.println(payloadDetected ? "YES" : "NO");
}

// ─────────────────────────────────────────────────────────────
// COMMAND PARSER
// ─────────────────────────────────────────────────────────────
void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if      (cmd == "on")  { digitalWrite(EN_PIN, LOW);  Serial.println("MOTOR ON");  }
  else if (cmd == "off") { digitalWrite(EN_PIN, HIGH); Serial.println("MOTOR OFF"); }
  else if (cmd == "r")   moveRight();
  else if (cmd == "l")   moveLeft();
  else if (cmd == "h")   moveHome();
  else if (cmd == "p")   printStatus();
  else if (cmd == "s")   stepper.stop();
  else if (cmd == "probe") {
    Serial.println("MANUAL PROBE TRIGGERED");
    startHoming();
  }
  else if (cmd == "retryhoming") {
    if (systemStage != STAGE_ERROR) {
      Serial.println("SEQUENCE: not currently in an error state, nothing to retry");
    } else {
      Serial.println("SEQUENCE: manual retry requested — re-attempting Tower homing");
      systemErrorMessage = "";
      systemStage = STAGE_WAITING_TOWER_LINK;
      lastHomingSendTryMs = 0;   // allow immediate retry, not throttled
    }
  }
  else if (cmd == "twhome") {
    ASRS_Master &m = activeMaster();
    if (!towerLinkReady) {
      Serial.println("TOWER not ready (not paired/connected yet)");
    } else if (m.operationActive()) {
      Serial.println("TOWER busy — try again after current operation finishes");
    } else if (m.sendHomingCommand(true, true)) {
      Serial.println("TOWER: homing accepted");
    } else {
      Serial.print("TOWER: homing NOT accepted: ");
      Serial.println(asrsErrorName(m.lastError()));
    }
  }
  else if (cmd == "twcoords") {
    ASRS_Master &m = activeMaster();
    ASRS_Coordinates coordinates;
    if (m.requestCoordinates(coordinates)) {
      if (USE_ESPNOW_FOR_TOWER) towerEspNowSession.recordPeerActivity();
      Serial.print("TOWER coords: X="); Serial.print(coordinates.x);
      Serial.print("  Z=");             Serial.println(coordinates.z);
    } else {
      Serial.print("TOWER coords FAILED: ");
      Serial.println(asrsErrorName(m.lastError()));
    }
  }
  else if (cmd.startsWith("twmove")) {
    // Format: "twmove <x> <z>"  e.g. "twmove 100 100"
    int firstSpace = cmd.indexOf(' ');
    int secondSpace = cmd.indexOf(' ', firstSpace + 1);
    ASRS_Master &m = activeMaster();
    if (firstSpace == -1 || secondSpace == -1) {
      Serial.println("Usage: twmove <x> <z>   e.g. twmove 100 100");
    } else if (!towerLinkReady) {
      Serial.println("TOWER not ready (not paired/connected yet)");
    } else if (m.operationActive()) {
      Serial.println("TOWER busy — try again after current operation finishes");
    } else {
      int32_t reqX = cmd.substring(firstSpace + 1, secondSpace).toInt();
      int32_t reqZ = cmd.substring(secondSpace + 1).toInt();
      if (m.sendTravelCommand(reqX, reqZ)) {
        targetX = reqX; targetZ = reqZ;
        Serial.print("TOWER: move accepted, X="); Serial.print(reqX);
        Serial.print(" Z="); Serial.println(reqZ);
      } else {
        Serial.print("TOWER: move NOT accepted: ");
        Serial.println(asrsErrorName(m.lastError()));
      }
    }
  }
  else if (cmd.length() >= 2) {
    char  d  = cmd.charAt(0);
    float mm = cmd.substring(1).toFloat();
    if      (d == 'e') moveToMM( mm);
    else if (d == 'x') moveToMM(-mm);
    else Serial.println("UNKNOWN: " + cmd);
  }
  else Serial.println("UNKNOWN: " + cmd);
}

// ─────────────────────────────────────────────────────────────
// SETUP
// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);

  // Limit switch: internal pull-up as backup, matches external R1 10k pull-up
  pinMode(LIMIT_PIN, INPUT_PULLUP);
  pinMode(IR_SENSOR_PIN, INPUT);

  currentSoftZone = calcSoftZone(currentSpeed);
  stepper.setMaxSpeed(currentSpeed);
  stepper.setAcceleration(ACCELERATION);
  stepper.setCurrentPosition(HOME_POSITION);
  lastSpeedLimit = currentSpeed;

  // Y-axis homing no longer starts here — it now waits for Stage 1
  // (Link Check) to complete first. See STAGE_LINK_CHECK in
  // updateSystemSequence(), which calls startHoming() only once
  // BOTH the Tower is paired AND the Rack has sent slot data —
  // both links are required, with no timeout bypass for either.

  // AP serves the control page; STA mode provides the ESP-NOW interface.
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(ssid, password, ESP_NOW_CHANNEL);
  Serial.println("\nWiFi AP: ASRS_ARM");
  Serial.print("IP: "); Serial.println(WiFi.softAPIP());
  Serial.print("ESP-NOW receiver STA MAC: "); Serial.println(WiFi.macAddress());
  Serial.println("Allowed rack MAC: set RACK_MAC in this sketch");
  Serial.print("ESP-NOW channel: "); Serial.println(ESP_NOW_CHANNEL);

  // Resolve www.g15arm.local to this ESP while connected to ASRS_ARM.
  dnsServer.start(53, "*", WiFi.softAPIP());

  // ── ARM <-> Tower link setup ──────────────────────────────
  // ASRS_ESPNow_MasterSession::begin() calls esp_now_init() internally
  // AND resets WiFi.mode(WIFI_STA) — both would break the rack-slot
  // receiver and the web UI's softAP, so we fix both right after.
  if (USE_ESPNOW_FOR_TOWER) {
    if (!towerEspNowSession.begin(ESPNOW_TOWER_CHANNEL, ESPNOW_PAIRING_TIMEOUT_MS, &Serial)) {
      Serial.println("TOWER: initial ESP-NOW pairing did not complete, will keep retrying");
    }

    WiFi.mode(WIFI_AP_STA);   // restore AP mode — ESP-NOW init above reset it to STA-only
    esp_now_register_recv_cb(combinedReceiveCallback);   // our merged handler wins
    Serial.println("TOWER: ESP-NOW link initialised (primary)");
  } else {
    towerUartComm.begin(ASRS_UART_BAUD, ASRS_UART_RX_PIN, ASRS_UART_TX_PIN);
    Serial.println("TOWER: UART link initialised (backup, GPIO17 Tx / GPIO18 Rx, 9600 baud)");
  }

  server.on("/",            handleRoot);
  server.on("/cmd",         handleCommand);
  server.on("/pos",         handlePosition);
  server.on("/speed",       handleSpeed);
  server.on("/slots",       handleSlots);
  server.on("/advance",     handleAdvance);
  server.on("/tower",       handleTower);        // ← X/Z Tower dispatch
  server.on("/towerstatus", handleTowerStatus);  // ← Tower poll
  server.on("/retryhoming", handleRetryHoming);  // ← resume sequence after error
  server.on("/pickplace",   handlePickPlace);    // ← Pick/Place Sequencer
  server.on("/rackconfig",  handleRackConfig);   // ← Rack slot settings (Advance panel)
  server.begin();

  Serial.println("Web Server Started");
}

// ─────────────────────────────────────────────────────────────
// LOOP
// ─────────────────────────────────────────────────────────────
void loop() {
  updatePayloadSensor();

  // Keep the local DNS responder active for www.g15arm.local.
  dnsServer.processNextRequest();

  // While homing is in progress, run ONLY the homing state machine
  // for the stepper — but the Tower ESP-NOW link still needs its
  // update() called every tick to keep pairing/heartbeats alive,
  // otherwise it never gets a chance to pair while homing is busy.
  if (homingState != HOMING_DONE) {
    updateHoming();
    updateTowerLink();
    updateSystemSequence();
    server.handleClient();   // keep web UI responsive during homing
    return;
  }

  updateSoftLimits();
  stepper.run();
  updateTowerLink();
  updateSystemSequence();
  updatePickPlaceSequencer();

  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    processCommand(cmd);
  }

  server.handleClient();
}
