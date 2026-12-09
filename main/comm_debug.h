#pragma once
#include <Arduino.h>
#include <string.h>
#include "config.h"

#if ACTIVE_DEBUG_TRANSPORT == DEBUG_TRANSPORT_WIFI
  #include <WiFi.h>
  #include <AsyncTCP.h>
  #include <ESPAsyncWebServer.h>
#endif

#if ACTIVE_DEBUG_TRANSPORT == DEBUG_TRANSPORT_WIFI
static const char DEBUG_INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>ESP32-S3 LineBot Debug</title>
<style>
  :root{--bg:#0f172a;--card:#1e293b;--fg:#f1f5f9;--muted:#94a3b8;--acc:#38bdf8;--ok:#22c55e;--warn:#f59e0b;--bad:#ef4444;}
  *{box-sizing:border-box;font-family:system-ui,-apple-system,sans-serif}
  body{margin:0;padding:12px;background:var(--bg);color:var(--fg)}
  h1{font-size:1.1rem;margin:0 0 8px;display:flex;justify-content:space-between;align-items:center}
  .badge{padding:3px 9px;border-radius:99px;font-size:.75rem;font-weight:700;background:#334155}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(290px,1fr));gap:10px}
  .card{background:var(--card);border-radius:10px;padding:12px;border:1px solid #334155}
  .card h2{font-size:.9rem;margin:0 0 8px;color:var(--acc);text-transform:uppercase;letter-spacing:.04em}
  .bars{display:flex;gap:8px;align-items:flex-end;height:96px;padding:6px;background:#0b1220;border-radius:8px}
  .bar-col{flex:1;display:flex;flex-direction:column;align-items:center;height:100%}
  .bar-wrap{flex:1;width:100%;display:flex;align-items:flex-end;background:#1e293b;border-radius:4px;overflow:hidden}
  .bar-fill{width:100%;background:linear-gradient(180deg,#38bdf8,#0284c7);transition:height .06s linear}
  .bar-val{font-size:.7rem;color:var(--muted);margin-top:3px}
  .pos-track{position:relative;height:14px;background:#0b1220;border-radius:7px;margin:10px 0 6px}
  .pos-dot{position:absolute;top:1px;width:12px;height:12px;border-radius:50%;background:var(--ok);transform:translateX(-50%);left:50%}
  .stats{display:flex;justify-content:space-between;font-size:.82rem;color:var(--muted)}
  .stats b{color:var(--fg)}
  .btns{display:flex;flex-wrap:wrap;gap:6px}
  button{border:0;border-radius:7px;padding:8px 11px;font-weight:600;color:#fff;background:#334155;cursor:pointer;font-size:.82rem}
  button.run{background:#16a34a} button.stop{background:#dc2626} button.cal{background:#9333ea} button.save{background:#0284c7}
  .row{display:grid;grid-template-columns:105px 1fr 56px;gap:8px;align-items:center;margin:6px 0;font-size:.82rem}
  input[type=range]{width:100%;accent-color:var(--acc)}
  input[type=number]{width:100%;background:#0b1220;color:var(--fg);border:1px solid #334155;border-radius:5px;padding:4px 6px;font-size:.82rem}
  .dpad{display:grid;grid-template-columns:repeat(3,64px);gap:6px;justify-content:center;margin-top:6px}
  .dpad button{padding:11px 0}
  .muted{font-size:.75rem;color:var(--muted)}
</style>
</head>
<body>
<h1>
  <span>ESP32-S3 LineBot</span>
  <span>
    <span id="wsBadge" class="badge">WS: --</span>
    <span id="modeBadge" class="badge">MODE: --</span>
    <span id="accessBadge" class="badge">VIEW ONLY</span>
  </span>
</h1>

<div class="grid">
  <div class="card">
    <h2>Telemetry QTR-5RC & HC-SR04</h2>
    <div class="bars" id="bars">
      <div class="bar-col"><div class="bar-wrap"><div class="bar-fill" id="b0"></div></div><div class="bar-val" id="v0">0</div></div>
      <div class="bar-col"><div class="bar-wrap"><div class="bar-fill" id="b1"></div></div><div class="bar-val" id="v1">0</div></div>
      <div class="bar-col"><div class="bar-wrap"><div class="bar-fill" id="b2"></div></div><div class="bar-val" id="v2">0</div></div>
      <div class="bar-col"><div class="bar-wrap"><div class="bar-fill" id="b3"></div></div><div class="bar-val" id="v3">0</div></div>
      <div class="bar-col"><div class="bar-wrap"><div class="bar-fill" id="b4"></div></div><div class="bar-val" id="v4">0</div></div>
    </div>
    <div class="pos-track"><div class="pos-dot" id="posDot"></div></div>
    <div class="stats">
      <span>Pos: <b id="posVal">0.00</b></span>
      <span>Line: <b id="hasLine">--</b></span>
      <span>Dist: <b id="distVal">--</b> cm</span>
      <span>Cal: <b id="calBadge">--</b></span>
    </div>
    <div class="btns" style="margin-top:10px">
      <button class="run" onclick="sendCmd('RUN')">RUN</button>
      <button onclick="sendCmd('STANDBY')">STANDBY</button>
      <button class="stop" onclick="sendCmd('STOP')">STOP</button>
      <button class="cal" onclick="sendCmd('CAL')">CAL QTR (3.5s)</button>
      <button class="save" onclick="sendCmd('SAVE')">SAVE NVS</button>
    </div>
    <p class="muted" id="calInfo" style="margin:8px 0 0">Min/Max: --</p>
  </div>

  <div class="card">
    <h2>PID &amp; Speed Tuning (Live)</h2>
    <div class="row"><label>Kp</label><input id="kp" type="range" min="0" max="150" step="0.5" oninput="syncNum('kp')"><input id="kp_n" type="number" step="0.5" onchange="syncRng('kp')"></div>
    <div class="row"><label>Ki</label><input id="ki" type="range" min="0" max="20" step="0.1" oninput="syncNum('ki')"><input id="ki_n" type="number" step="0.1" onchange="syncRng('ki')"></div>
    <div class="row"><label>Kd</label><input id="kd" type="range" min="0" max="80" step="0.5" oninput="syncNum('kd')"><input id="kd_n" type="number" step="0.5" onchange="syncRng('kd')"></div>
    <div class="row"><label>Base Speed</label><input id="base" type="range" min="0" max="255" step="1" oninput="syncNum('base')"><input id="base_n" type="number" step="1" onchange="syncRng('base')"></div>
    <div class="row"><label>Max Speed</label><input id="max" type="range" min="0" max="255" step="1" oninput="syncNum('max')"><input id="max_n" type="number" step="1" onchange="syncRng('max')"></div>
    <div class="row"><label>Turn Speed</label><input id="turn" type="range" min="0" max="255" step="1" oninput="syncNum('turn')"><input id="turn_n" type="number" step="1" onchange="syncRng('turn')"></div>
    <div class="row"><label>Stop Dist (cm)</label><input id="stopd" type="range" min="3" max="40" step="0.5" oninput="syncNum('stopd')"><input id="stopd_n" type="number" step="0.5" onchange="syncRng('stopd')"></div>
    <div class="row"><label>Threshold</label><input id="thresh" type="range" min="50" max="800" step="10" oninput="syncNum('thresh')"><input id="thresh_n" type="number" step="10" onchange="syncRng('thresh')"></div>
    <div class="row"><label>Slew Step</label><input id="slew" type="range" min="0" max="80" step="2" oninput="syncNum('slew')"><input id="slew_n" type="number" step="2" onchange="syncRng('slew')"></div>
    <div class="btns" style="margin-top:8px">
      <button onclick="toggleLineType()" id="lineBtn">Line: BLACK</button>
      <button class="save" onclick="pushConfig()">Apply SET</button>
      <button onclick="fetchCfg()">Reload</button>
    </div>
  </div>

  <div class="card">
    <h2>Manual Jog &amp; Servo (DEBUG)</h2>
    <div class="dpad">
      <div></div><button onclick="sendCmd('FWD')">FWD</button><div></div>
      <button onclick="sendCmd('LEFT')">LEFT</button>
      <button class="stop" onclick="sendCmd('STOP')">STOP</button>
      <button onclick="sendCmd('RIGHT')">RIGHT</button>
      <div></div><button onclick="sendCmd('BACK')">BACK</button><div></div>
    </div>
    <div class="row" style="margin-top:12px">
      <label>Servo (deg)</label>
      <input id="srv" type="range" min="0" max="180" value="90" oninput="document.getElementById('srv_n').value=this.value;sendCmd('SERVO:'+this.value)">
      <input id="srv_n" type="number" min="0" max="180" value="90" onchange="document.getElementById('srv').value=this.value;sendCmd('SERVO:'+this.value)">
    </div>
    <div class="btns" style="margin-top:8px">
      <button onclick="toggleFlag('inva')" id="invaBtn">Inv Left (A): OFF</button>
      <button onclick="toggleFlag('invb')" id="invbBtn">Inv Right (B): OFF</button>
      <button onclick="toggleFlag('swap')" id="swapBtn">Swap L&lt;-&gt;R: OFF</button>
      <button onclick="toggleFlag('revs')" id="revsBtn">Rev Sensors: OFF</button>
    </div>
    <p class="muted" id="logLine">Ready.</p>
  </div>

  <div class="card">
    <h2>Obstacle Avoidance Tuning</h2>
    <div class="btns" style="margin-bottom:8px">
      <button onclick="toggleAvoid()" id="avoidBtn">Avoid: ON</button>
      <span class="muted" style="align-self:center">Pivot: <b id="pivotVal">5.50</b> ms/deg</span>
    </div>
    <div class="row"><label>Scan Step</label><input id="sstep" type="range" min="10" max="30" step="5" oninput="syncNum('sstep')"><input id="sstep_n" type="number" step="5" onchange="syncRng('sstep')"></div>
    <div class="row"><label>Settle ms</label><input id="settle" type="range" min="20" max="100" step="5" oninput="syncNum('settle')"><input id="settle_n" type="number" step="5" onchange="syncRng('settle')"></div>
    <div class="row"><label>Open Sector</label><input id="sopen" type="range" min="20" max="70" step="1" oninput="syncNum('sopen')"><input id="sopen_n" type="number" step="1" onchange="syncRng('sopen')"></div>
    <div class="row"><label>Wall Min (cm)</label><input id="wmin" type="range" min="6" max="25" step="0.5" oninput="syncNum('wmin')"><input id="wmin_n" type="number" step="0.5" onchange="syncRng('wmin')"></div>
    <div class="row"><label>Wall Max (cm)</label><input id="wmax" type="range" min="8" max="30" step="0.5" oninput="syncNum('wmax')"><input id="wmax_n" type="number" step="0.5" onchange="syncRng('wmax')"></div>
    <div class="row"><label>Exit Dist (cm)</label><input id="wexit" type="range" min="20" max="60" step="1" oninput="syncNum('wexit')"><input id="wexit_n" type="number" step="1" onchange="syncRng('wexit')"></div>
    <div class="row"><label>Wall Kp</label><input id="wkp" type="range" min="1" max="25" step="0.5" oninput="syncNum('wkp')"><input id="wkp_n" type="number" step="0.5" onchange="syncRng('wkp')"></div>
    <div class="row"><label>Obs Speed</label><input id="ospd" type="range" min="50" max="220" step="5" oninput="syncNum('ospd')"><input id="ospd_n" type="number" step="5" onchange="syncRng('ospd')"></div>
    <div class="row"><label>Clearance ms</label><input id="clrms" type="range" min="50" max="800" step="20" oninput="syncNum('clrms')"><input id="clrms_n" type="number" step="20" onchange="syncRng('clrms')"></div>
    <div class="row"><label>Arc Inner</label><input id="ain" type="range" min="0" max="150" step="5" oninput="syncNum('ain')"><input id="ain_n" type="number" step="5" onchange="syncRng('ain')"></div>
    <div class="row"><label>Arc Outer</label><input id="aout" type="range" min="60" max="220" step="5" oninput="syncNum('aout')"><input id="aout_n" type="number" step="5" onchange="syncRng('aout')"></div>
    <div class="row"><label>Align Timeout</label><input id="alignto" type="range" min="300" max="5000" step="100" oninput="syncNum('alignto')"><input id="alignto_n" type="number" step="100" onchange="syncRng('alignto')"></div>
  </div>

  <div class="card">
    <h2>360&deg; Spin Calibration (DEBUG)</h2>
    <div class="row"><label>Test Speed</label><input id="spinspd" type="range" min="60" max="220" step="5" value="135" oninput="document.getElementById('spinspd_n').value=this.value"><input id="spinspd_n" type="number" min="60" max="220" step="5" value="135" onchange="document.getElementById('spinspd').value=this.value"></div>
    <div class="btns" style="margin:8px 0">
      <button class="cal" onpointerdown="spinGo('L')" onpointerup="spinEnd()" onpointercancel="spinEnd()">Hold 360&deg; LEFT</button>
      <button class="cal" onpointerdown="spinGo('R')" onpointerup="spinEnd()" onpointercancel="spinEnd()">Hold 360&deg; RIGHT</button>
      <button onclick="spinGo('L')">Start L</button>
      <button onclick="spinGo('R')">Start R</button>
      <button class="stop" onclick="spinEnd()">End 360&deg; &amp; Record</button>
      <button onclick="sendCmd('SPIN_CLEAR')">Clear Curve</button>
    </div>
    <p class="muted" id="turnCurveInfo">Curve: default (no 360&deg; samples yet)</p>
  </div>
</div>

<script>
let ws, lineBlack = true, avoidOn = true;
const flags = {inva:false, invb:false, swap:false, revs:false};

function syncNum(k){ document.getElementById(k+'_n').value = document.getElementById(k).value; pushConfig(); }
function syncRng(k){ document.getElementById(k).value = document.getElementById(k+'_n').value; pushConfig(); }
function toggleLineType(){ lineBlack = !lineBlack; updateLineBtn(); pushConfig(); }
function updateLineBtn(){ document.getElementById('lineBtn').textContent = lineBlack ? 'Line: BLACK' : 'Line: WHITE'; }
function toggleAvoid(){ avoidOn = !avoidOn; updateAvoidBtn(); pushConfig(); }
function updateAvoidBtn(){ document.getElementById('avoidBtn').textContent = avoidOn ? 'Avoid: ON' : 'Avoid: OFF'; }
function toggleFlag(k){ flags[k] = !flags[k]; updateFlagBtns(); pushConfig(); }
function updateFlagBtns(){
  document.getElementById('invaBtn').textContent = 'Inv Left (A): ' + (flags.inva ? 'ON' : 'OFF');
  document.getElementById('invbBtn').textContent = 'Inv Right (B): ' + (flags.invb ? 'ON' : 'OFF');
  document.getElementById('swapBtn').textContent = 'Swap L<->R: ' + (flags.swap ? 'ON' : 'OFF');
  document.getElementById('revsBtn').textContent = 'Rev Sensors: ' + (flags.revs ? 'ON' : 'OFF');
}
function spinGo(dir){ const s = document.getElementById('spinspd_n').value || 135; sendCmd('SPIN_GO:' + dir + ',' + s); }
function spinEnd(){ sendCmd('SPIN_END'); }

function sendCmd(c){
  document.getElementById('logLine').textContent = 'TX: ' + c;
  if(ws && ws.readyState === 1){ ws.send(c); }
  else { fetch('/cmd?c=' + encodeURIComponent(c)); }
}

function pushConfig(){
  const parts = [
    'KP=' + document.getElementById('kp_n').value,
    'KI=' + document.getElementById('ki_n').value,
    'KD=' + document.getElementById('kd_n').value,
    'BASE=' + document.getElementById('base_n').value,
    'MAX=' + document.getElementById('max_n').value,
    'TURN=' + document.getElementById('turn_n').value,
    'STOPD=' + document.getElementById('stopd_n').value,
    'THRESH=' + document.getElementById('thresh_n').value,
    'SLEW=' + document.getElementById('slew_n').value,
    'BLACK=' + (lineBlack ? 1 : 0),
    'AVOID=' + (avoidOn ? 1 : 0),
    'SSTEP=' + document.getElementById('sstep_n').value,
    'SETTLE=' + document.getElementById('settle_n').value,
    'SOPEN=' + document.getElementById('sopen_n').value,
    'WMIN=' + document.getElementById('wmin_n').value,
    'WMAX=' + document.getElementById('wmax_n').value,
    'WEXIT=' + document.getElementById('wexit_n').value,
    'WKP=' + document.getElementById('wkp_n').value,
    'OSPD=' + document.getElementById('ospd_n').value,
    'CLRMS=' + document.getElementById('clrms_n').value,
    'AIN=' + document.getElementById('ain_n').value,
    'AOUT=' + document.getElementById('aout_n').value,
    'ALIGNTO=' + document.getElementById('alignto_n').value,
    'INVA=' + (flags.inva ? 1 : 0),
    'INVB=' + (flags.invb ? 1 : 0),
    'SWAP=' + (flags.swap ? 1 : 0),
    'REVS=' + (flags.revs ? 1 : 0)
  ];
  sendCmd('SET:' + parts.join(','));
}

function applyCfgObj(c){
  const map = {kp:'kp',ki:'ki',kd:'kd',base:'base',max:'max',turn:'turn',stopd:'stopd',thresh:'thresh',slew:'slew',
               sstep:'sstep',settle:'settle',sopen:'sopen',wmin:'wmin',wmax:'wmax',wexit:'wexit',wkp:'wkp',ospd:'ospd',clrms:'clrms',ain:'ain',aout:'aout',
               alignto:'alignto'};
  for(const k in map){
    if(c[k] !== undefined){
      document.getElementById(map[k]).value = c[k];
      document.getElementById(map[k]+'_n').value = c[k];
    }
  }
  if(c.black !== undefined){ lineBlack = !!c.black; updateLineBtn(); }
  if(c.avoid !== undefined){ avoidOn = !!c.avoid; updateAvoidBtn(); }
  if(c.inva !== undefined){ flags.inva = !!c.inva; }
  if(c.invb !== undefined){ flags.invb = !!c.invb; }
  if(c.swap !== undefined){ flags.swap = !!c.swap; }
  if(c.revs !== undefined){ flags.revs = !!c.revs; }
  updateFlagBtns();
  if(c.pivotMs !== undefined){ document.getElementById('pivotVal').textContent = Number(c.pivotMs).toFixed(2); }
  if(Array.isArray(c.curve)){
    if(c.curve.length === 0){
      document.getElementById('turnCurveInfo').textContent = 'Curve: default (no 360° samples yet)';
    } else {
      document.getElementById('turnCurveInfo').textContent = 'Curve: ' + c.curve.map(p => p.s + '->' + Number(p.m).toFixed(2) + 'ms/deg').join(' | ');
    }
  }
  if(c.calValid !== undefined){
    document.getElementById('calBadge').textContent = c.calValid ? 'OK' : 'UNCAL';
  }
  if(c.min && c.max){
    document.getElementById('calInfo').textContent = 'Min:['+c.min.join(',')+'] Max:['+c.max.join(',')+']';
  }
}

function handleMsg(raw){
  try{
    const d = JSON.parse(raw);
    if(d.type === 'cfg' || d.kp !== undefined){ applyCfgObj(d); }
    if(d.mode){
      document.getElementById('modeBadge').textContent = 'MODE: ' + d.mode;
      if(d.readOnly !== undefined){ setReadOnly(!!d.readOnly); }
    }
    if(Array.isArray(d.line)){
      for(let i=0;i<5;i++){
        const v = d.line[i] || 0;
        document.getElementById('b'+i).style.height = Math.min(100, Math.round(v/10)) + '%';
        document.getElementById('v'+i).textContent = v;
      }
    }
    if(d.pos !== undefined){
      document.getElementById('posVal').textContent = Number(d.pos).toFixed(2);
      const pct = ((Number(d.pos) + 2.0) / 4.0) * 100.0;
      document.getElementById('posDot').style.left = Math.max(0, Math.min(100, pct)) + '%';
    }
    if(d.hasLine !== undefined){ document.getElementById('hasLine').textContent = d.hasLine ? 'YES' : 'NO'; }
    if(d.dist !== undefined){
      document.getElementById('distVal').textContent = Number(d.dist) < 0 ? '--' : Number(d.dist).toFixed(1);
    }
    if(d.event){ document.getElementById('logLine').textContent = 'EVT: ' + raw; }
    if(d.ack){ document.getElementById('logLine').textContent = 'ACK: ' + raw; }
  }catch(e){}
}

function fetchCfg(){ fetch('/config').then(r=>r.json()).then(applyCfgObj).catch(()=>{}); }

function setReadOnly(readOnly){
  document.getElementById('accessBadge').textContent = readOnly ? 'VIEW ONLY' : 'DEBUG CONTROL';
  document.getElementById('accessBadge').style.background = readOnly ? '#92400e' : '#15803d';
  document.querySelectorAll('button,input').forEach(el=>{ el.disabled = readOnly; });
}

function connectWs(){
  ws = new WebSocket('ws://' + location.host + '/ws');
  ws.onopen = ()=>{ document.getElementById('wsBadge').textContent='WS: ON'; document.getElementById('wsBadge').style.background='#15803d'; fetchCfg(); };
  ws.onclose = ()=>{ document.getElementById('wsBadge').textContent='WS: OFF'; document.getElementById('wsBadge').style.background='#991b1b'; setTimeout(connectWs, 1200); };
  ws.onmessage = (e)=>handleMsg(e.data);
}
setReadOnly(true);
fetchCfg();
connectWs();
</script>
</body>
</html>
)rawliteral";
#endif

class DebugCommModule {
public:
  String pendingCommand = "";

  void begin() {
    // Khong bat Wi-Fi khi khoi dong o MODE_STANDBY de tiet kiem pin va CPU
    _wifiActive = false;
  }

  bool isWiFiActive() const {
    return _wifiActive;
  }

  void setControlEnabled(bool enabled) {
    portENTER_CRITICAL(&_cmdMux);
    _controlEnabled = enabled;
    if (!enabled) {
      memset(_cmdQueue, 0, sizeof(_cmdQueue));
      _queueHead = 0;
      _queueTail = 0;
      _queueCount = 0;
    }
    portEXIT_CRITICAL(&_cmdMux);
    if (!enabled) pendingCommand = "";
  }

  void startWiFi() {
#if ACTIVE_DEBUG_TRANSPORT == DEBUG_TRANSPORT_WIFI
    if (_wifiActive) return;

    WiFi.mode(WIFI_AP);
    WiFi.softAP(DEBUG_AP_SSID, DEBUG_AP_PASS);

    if (!_routesRegistered) {
      _ws.onEvent([this](AsyncWebSocket *server, AsyncWebSocketClient *client,
                         AwsEventType type, void *arg, uint8_t *data, size_t len) {
        (void)server;
        if (type == WS_EVT_CONNECT) {
          String cfgSnap = getConfigSnapshot();
          if (cfgSnap.length() > 2) client->text(cfgSnap);
          String telSnap = getLastTelemetry();
          if (telSnap.length() > 2) client->text(telSnap);
        } else if (type == WS_EVT_DATA) {
          AwsFrameInfo *info = (AwsFrameInfo *)arg;
          if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
            String msg;
            msg.reserve(len + 1);
            for (size_t i = 0; i < len; i++) {
              msg += (char)data[i];
            }
            if (!enqueueCommand(msg)) {
              client->text("{\"error\":\"command rejected\"}");
            }
          }
        }
      });
      _server.addHandler(&_ws);

      _server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
        request->send(200, "text/html", DEBUG_INDEX_HTML);
      });

      _server.on("/cmd", HTTP_GET, [this](AsyncWebServerRequest *request) {
        if (!isControlEnabled()) {
          request->send(403, "text/plain", "Remote control is only available in DEBUG mode");
          return;
        }
        if (request->hasParam("c")) {
          String c = request->getParam("c")->value();
          if (enqueueCommand(c)) {
            request->send(200, "text/plain", "OK: " + c);
          } else {
            request->send(503, "text/plain", "Command queue full or command too long");
          }
        } else {
          request->send(400, "text/plain", "Missing ?c=...");
        }
      });

      _server.on("/status", HTTP_GET, [this](AsyncWebServerRequest *request) {
        request->send(200, "application/json", getLastTelemetry());
      });

      _server.on("/config", HTTP_GET, [this](AsyncWebServerRequest *request) {
        request->send(200, "application/json", getConfigSnapshot());
      });

      _routesRegistered = true;
    }

    _ws.enable(true);
    _server.begin();
    _wifiActive = true;
    Serial.print("[DEBUG WIFI] AP SSID: ");
    Serial.print(DEBUG_AP_SSID);
    Serial.print(" | IP: ");
    Serial.println(WiFi.softAPIP());
#endif
  }

  void stopWiFi() {
#if ACTIVE_DEBUG_TRANSPORT == DEBUG_TRANSPORT_WIFI
    if (!_wifiActive) return;

    _ws.enable(false);
    _ws.closeAll();
    _server.end();
    WiFi.softAPdisconnect(true);
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    _wifiActive = false;
    Serial.println("[DEBUG WIFI] Da tat Wi-Fi & WebServer.");
#endif
  }

  // Alias giu tinh ro rang khi dieu khien theo che do
  void startDebug() { startWiFi(); }
  void stopDebug() { stopWiFi(); }

  void poll() {
#if ACTIVE_DEBUG_TRANSPORT == DEBUG_TRANSPORT_WIFI
    if (!_wifiActive) return;
    unsigned long now = millis();
    if (now - _lastCleanupMs >= 500UL) {
      _lastCleanupMs = now;
      _ws.cleanupClients();
    }
#endif
  }

  bool enqueueCommand(const String &cmd) {
    String trimmed = cmd;
    trimmed.trim();
    if (trimmed.length() == 0) return true;
    if (trimmed.length() >= CMD_MAX_LEN) return false;

    char command[CMD_MAX_LEN];
    size_t commandLen = trimmed.length();
    memcpy(command, trimmed.c_str(), commandLen + 1);

    portENTER_CRITICAL(&_cmdMux);
    if (!_controlEnabled) {
      portEXIT_CRITICAL(&_cmdMux);
      return false;
    }
    if (_queueCount >= CMD_QUEUE_CAP) {
      portEXIT_CRITICAL(&_cmdMux);
      return false;
    }
    memcpy(_cmdQueue[_queueTail], command, commandLen + 1);
    _queueTail = (_queueTail + 1) % CMD_QUEUE_CAP;
    _queueCount++;
    portEXIT_CRITICAL(&_cmdMux);
    return true;
  }

  bool isControlEnabled() {
    portENTER_CRITICAL(&_cmdMux);
    bool enabled = _controlEnabled;
    portEXIT_CRITICAL(&_cmdMux);
    return enabled;
  }

  bool hasCommand(String &outCmd) {
    if (pendingCommand.length() > 0) {
      outCmd = pendingCommand;
      outCmd.trim();
      pendingCommand = "";
      return true;
    }

    char command[CMD_MAX_LEN] = {};
    bool found = false;
    portENTER_CRITICAL(&_cmdMux);
    if (_queueCount > 0) {
      memcpy(command, _cmdQueue[_queueHead], sizeof(command));
      memset(_cmdQueue[_queueHead], 0, CMD_MAX_LEN);
      _queueHead = (_queueHead + 1) % CMD_QUEUE_CAP;
      _queueCount--;
      found = true;
    }
    portEXIT_CRITICAL(&_cmdMux);
    if (found) outCmd = command;
    return found;
  }

  void setConfigSnapshot(const String &json) {
    if (json.length() >= SNAPSHOT_CAP) {
      Serial.println("[DEBUG] Config snapshot exceeds buffer capacity.");
      return;
    }
    portENTER_CRITICAL(&_dataMux);
    memcpy(_configSnapshot, json.c_str(), json.length() + 1);
    portEXIT_CRITICAL(&_dataMux);
  }

  void sendTelemetry(const String &msg) {
    if (msg.length() >= SNAPSHOT_CAP) {
      Serial.println("[DEBUG] Telemetry exceeds buffer capacity.");
      return;
    }
    portENTER_CRITICAL(&_dataMux);
    memcpy(_lastTelemetry, msg.c_str(), msg.length() + 1);
    portEXIT_CRITICAL(&_dataMux);

#if ACTIVE_DEBUG_TRANSPORT == DEBUG_TRANSPORT_WIFI
    if (_wifiActive && _ws.count() > 0) {
      _ws.textAll(msg);
    }
#endif
  }

private:
  static constexpr size_t CMD_QUEUE_CAP = 12;
  static constexpr size_t CMD_MAX_LEN = 256;
  static constexpr size_t SNAPSHOT_CAP = 1024;

  char _cmdQueue[CMD_QUEUE_CAP][CMD_MAX_LEN] = {};
  size_t _queueHead = 0;
  size_t _queueTail = 0;
  size_t _queueCount = 0;
  bool _controlEnabled = false;

  char _lastTelemetry[SNAPSHOT_CAP] = "{}";
  char _configSnapshot[SNAPSHOT_CAP] = "{}";
  bool _wifiActive = false;

  portMUX_TYPE _cmdMux = portMUX_INITIALIZER_UNLOCKED;
  portMUX_TYPE _dataMux = portMUX_INITIALIZER_UNLOCKED;

#if ACTIVE_DEBUG_TRANSPORT == DEBUG_TRANSPORT_WIFI
  AsyncWebServer _server{80};
  AsyncWebSocket _ws{"/ws"};
  bool _routesRegistered = false;
  unsigned long _lastCleanupMs = 0;
#endif

  String getLastTelemetry() {
    char copy[SNAPSHOT_CAP];
    portENTER_CRITICAL(&_dataMux);
    memcpy(copy, _lastTelemetry, sizeof(copy));
    portEXIT_CRITICAL(&_dataMux);
    return String(copy);
  }

  String getConfigSnapshot() {
    char copy[SNAPSHOT_CAP];
    portENTER_CRITICAL(&_dataMux);
    memcpy(copy, _configSnapshot, sizeof(copy));
    portEXIT_CRITICAL(&_dataMux);
    return String(copy);
  }
};
