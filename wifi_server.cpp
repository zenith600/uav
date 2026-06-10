#include "wifi_server.h"
#include "shared_state.h"
#include "user_config.h"
#include "gps_nav.h"
#include <ArduinoJson.h>
#include <LittleFS.h>

DroneWebServer DroneSrv;

// ── Dashboard HTML ────────────────────────────────────────────────────────────
static const char DASHBOARD[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>UAV Control</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:monospace;background:#111;color:#0f0;padding:8px;font-size:13px}
.card{background:#1a1a1a;border:1px solid #2a2a2a;border-radius:4px;padding:10px;margin-bottom:8px}
h3{color:#888;font-size:10px;text-transform:uppercase;letter-spacing:1px;margin-bottom:8px}
.row{display:flex;gap:8px;flex-wrap:wrap}
.col{flex:1;min-width:100px}
button{width:100%;padding:10px;font-size:13px;font-weight:bold;border:none;border-radius:4px;cursor:pointer;margin-bottom:4px;font-family:monospace}
.arm-btn{background:#1c3c1c;color:#0f0}
.arm-btn.on{background:#0f0;color:#000}
.disarm-btn{background:#3c1c1c;color:#f44}
.hover-btn{background:#1c2c3c;color:#4af}
.hover-btn.on{background:#4af;color:#000}
.cal-btn{background:#2c2c0a;color:#ff0}
.esc-btn{background:#2a1a0a;color:#fa0}
label{display:block;font-size:10px;color:#666;margin-bottom:2px}
input[type=range]{width:100%;accent-color:#0f0;margin-bottom:6px}
.tg{display:grid;grid-template-columns:1fr 1fr;gap:4px}
.tv{background:#0a0a0a;padding:6px;border-radius:3px}
.tl{font-size:9px;color:#444}
.tn{font-size:18px;font-weight:bold}
.mb{background:#0a0a0a;border-radius:3px;padding:4px 6px;margin-bottom:3px}
.mf{height:6px;background:#0f0;border-radius:2px;transition:width .1s}
.pr{display:grid;grid-template-columns:50px 1fr 1fr 1fr;gap:4px;align-items:center;margin-bottom:4px;font-size:11px}
input[type=number],input[type=text],select{background:#0a0a0a;color:#0f0;border:1px solid #2a2a2a;padding:7px;width:100%;font-family:monospace;font-size:11px;margin-bottom:4px}
.pr input{padding:2px 4px;margin-bottom:0}
.vr{font-size:11px;color:#0f0;text-align:right}
.status{display:flex;gap:12px;font-size:12px;align-items:center}
.dot{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:4px;vertical-align:middle}
.da{background:#f44}.ga{background:#0f0}.gh{background:#4af}.dh{background:#333}
.warn{color:#f80;font-size:10px;margin-bottom:6px}
.log-btn{background:#1a2a1a;color:#0f0}
.dl-btn{background:#1a1a2a;color:#4af}
.clr-btn{background:#2a1a1a;color:#f44}
.gps-btn{background:#132a1f;color:#0f0}
.gps-btn.on{background:#0f0;color:#000}
#flashInfo{font-size:11px;color:#888;margin-top:6px}
</style>
</head>
<body>

<div class="card">
  <h3>Status</h3>
  <div class="status">
    <span><span class="dot da" id="dotA"></span><span id="stA">DISARMED</span></span>
    <span><span class="dot dh" id="dotH"></span><span id="stH">MANUAL</span></span>
    <span id="stFs" style="color:#f80;display:none">&#9888; FAILSAFE LANDING</span>
  </div>
</div>

<div class="card">
  <h3>Telemetry</h3>
  <div class="tg">
    <div class="tv"><div class="tl">ROLL</div><div class="tn" id="tR">0.0&deg;</div></div>
    <div class="tv"><div class="tl">PITCH</div><div class="tn" id="tP">0.0&deg;</div></div>
    <div class="tv"><div class="tl">ALTITUDE</div><div class="tn" id="tA">0.0 cm</div></div>
    <div class="tv"><div class="tl">YAW RATE</div><div class="tn" id="tY">0.0 &deg;/s</div></div>
    <div class="tv" style="grid-column: span 2"><div class="tl">LIVE GPS</div><div class="tn" style="font-size:14px" id="tG">--</div></div>
  </div>
  <div style="margin-top:8px">
    <h3>Motors (&micro;s)</h3>
    <div class="mb"><div style="display:flex;justify-content:space-between;font-size:10px"><span>FL</span><span id="mFL">1000</span></div><div class="mf" id="bFL" style="width:0"></div></div>
    <div class="mb"><div style="display:flex;justify-content:space-between;font-size:10px"><span>FR</span><span id="mFR">1000</span></div><div class="mf" id="bFR" style="width:0"></div></div>
    <div class="mb"><div style="display:flex;justify-content:space-between;font-size:10px"><span>BR</span><span id="mBR">1000</span></div><div class="mf" id="bBR" style="width:0"></div></div>
    <div class="mb"><div style="display:flex;justify-content:space-between;font-size:10px"><span>BL</span><span id="mBL">1000</span></div><div class="mf" id="bBL" style="width:0"></div></div>
  </div>
</div>

<div class="card">
  <h3>Flight Controls</h3>
  <div class="row" style="margin-bottom:8px">
    <div class="col"><button class="arm-btn" id="btnA" onclick="toggleArm()">ARM</button></div>
    <div class="col"><button class="hover-btn" id="btnH" onclick="toggleHover()" disabled>HOVER</button></div>
  </div>
  <label>TARGET HOVER ALTITUDE (cm) <span class="vr">0 = current</span></label>
  <input type="number" id="hAlt" value="0" min="0" max="300" onchange="sendCmd()">
  <label>THROTTLE <span class="vr" id="vThr">0%</span></label>
  <input type="range" id="sThr" min="0" max="100" value="0" oninput="sendCmd()">
  <div class="row">
    <div class="col">
      <label>ROLL <span class="vr" id="vRoll">0&deg;</span></label>
      <input type="range" id="sRoll" min="-30" max="30" value="0" oninput="sendCmd()">
    </div>
    <div class="col">
      <label>PITCH <span class="vr" id="vPitch">0&deg;</span></label>
      <input type="range" id="sPitch" min="-30" max="30" value="0" oninput="sendCmd()">
    </div>
    <div class="col">
      <label>YAW <span class="vr" id="vYaw">0&deg;/s</span></label>
      <input type="range" id="sYaw" min="-100" max="100" value="0" oninput="sendCmd()">
    </div>
  </div>
</div>

<div class="card">
  <h3>GPS Follow</h3>
  <div class="tg" style="margin-bottom:8px">
    <div class="tv"><div class="tl">GPS</div><div class="tn" id="gpsFix">NO FIX</div></div>
    <div class="tv"><div class="tl">TARGET</div><div class="tn" id="gpsDist">-- m</div></div>
  </div>
  <label>POINT</label>
  <select id="gpsTarget" onchange="setGpsTarget()"></select>
  <div class="row">
    <div class="col"><button class="gps-btn" id="gpsFollowBtn" onclick="toggleGpsFollow()">GPS FOLLOW</button></div>
    <div class="col"><button class="clr-btn" onclick="deleteGpsPoint()">DELETE POINT</button></div>
  </div>
  <div class="row">
    <div class="col"><button class="gps-btn" onclick="addCurrentGpsPoint()">SET CURRENT POINT</button></div>
  </div>
  <label>CUSTOM NAME</label>
  <input type="text" id="gpsName" maxlength="15" placeholder="POINT">
  <div class="row">
    <div class="col"><input type="number" id="gpsLat" step="0.000001" placeholder="LAT"></div>
    <div class="col"><input type="number" id="gpsLon" step="0.000001" placeholder="LON"></div>
  </div>
  <button class="gps-btn" onclick="addCustomGpsPoint()">ADD CUSTOM POINT</button>
</div>

<div class="card">
  <h3>PID Tuning</h3>
  <div class="pr"><b></b><b>Kp</b><b>Ki</b><b>Kd</b></div>
  <div class="pr"><span>Roll</span>  <input type="number" id="rKp" step="0.01"><input type="number" id="rKi" step="0.001"><input type="number" id="rKd" step="0.01"></div>
  <div class="pr"><span>Pitch</span> <input type="number" id="pKp" step="0.01"><input type="number" id="pKi" step="0.001"><input type="number" id="pKd" step="0.01"></div>
  <div class="pr"><span>Yaw</span>   <input type="number" id="yKp" step="0.01"><input type="number" id="yKi" step="0.001"><input type="number" id="yKd" step="0.01"></div>
  <div class="pr"><span>Alt</span>   <input type="number" id="aKp" step="0.01"><input type="number" id="aKi" step="0.001"><input type="number" id="aKd" step="0.01"></div>
  <button class="cal-btn" onclick="savePID()">SAVE PID TO FLASH</button>
</div>

<div class="card">
  <h3>Calibration</h3>
  <button class="cal-btn" onclick="doCalibrate()">CALIBRATE LEVEL (place flat)</button>
</div>

<div class="card">
  <h3>ESC Calibration</h3>
  <p class="warn">&#9888; Battery must be DISCONNECTED before Enter Cal Mode.</p>
  <button class="esc-btn" onclick="esc('enter')">1. ENTER CAL MODE</button>
  <button class="esc-btn" onclick="esc('high')">2. SIGNAL HIGH (2000&micro;s)</button>
  <button class="esc-btn" onclick="esc('low')">3. SIGNAL LOW &mdash; NOW CONNECT BATTERY &rarr; wait for beeps</button>
  <button class="esc-btn" onclick="esc('exit')">4. EXIT CAL MODE</button>
</div>

<div class="card">
  <h3>Blackbox Logger</h3>
  <button class="log-btn" id="logBtn" onclick="toggleLog()">Start Recording</button>
  <button class="dl-btn" id="dlBtn" onclick="window.location='/log/download'" disabled>Download CSV</button>
  <button class="clr-btn" id="clrBtn" onclick="clearLog()">Clear CSV</button>
  <p id="flashInfo">Flash: --</p>
</div>

<script>
var armed=false,hover=false,landing=false,pid={};
var gpsPoints=[];
var cmd={arm:false,hover:false,throttle:0,roll:0,pitch:0,yaw:0,hoverAltCm:0,gpsFollow:false,gpsTarget:-1};

function toggleArm(){
  cmd.arm=!cmd.arm;
  if(!cmd.arm){cmd.hover=false;hover=false;cmd.throttle=0;document.getElementById('sThr').value=0;}
  armed=cmd.arm;
  document.getElementById('btnA').className='arm-btn'+(cmd.arm?' on':'');
  document.getElementById('btnH').disabled=!cmd.arm;
  sendCmd();
}
function toggleHover(){
  if(!cmd.arm)return;
  cmd.hover=!cmd.hover;
  hover=cmd.hover;
  document.getElementById('btnH').className='hover-btn'+(cmd.hover?' on':'');
  sendCmd();
}
function sendCmd(){
  cmd.throttle=document.getElementById('sThr').value/100;
  cmd.roll=parseFloat(document.getElementById('sRoll').value);
  cmd.pitch=parseFloat(document.getElementById('sPitch').value);
  cmd.yaw=parseFloat(document.getElementById('sYaw').value);
  cmd.hoverAltCm=parseFloat(document.getElementById('hAlt').value||'0');
  cmd.gpsTarget=parseInt(document.getElementById('gpsTarget').value||'-1');
  document.getElementById('vThr').textContent=Math.round(cmd.throttle*100)+'%';
  document.getElementById('vRoll').textContent=cmd.roll+'°';
  document.getElementById('vPitch').textContent=cmd.pitch+'°';
  document.getElementById('vYaw').textContent=cmd.yaw+'°/s';
  fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cmd)}).catch(()=>{});
}
['sRoll','sPitch','sYaw'].forEach(function(id){
  document.getElementById(id).addEventListener('pointerup',function(){
    this.value=0;sendCmd();
  });
});
function fetchTelem(){
  fetch('/telemetry').then(function(r){return r.json();}).then(function(d){
    document.getElementById('tR').textContent=d.roll.toFixed(1)+'°';
    document.getElementById('tP').textContent=d.pitch.toFixed(1)+'°';
    document.getElementById('tA').textContent=d.alt.toFixed(1)+' cm';
    document.getElementById('tY').textContent=d.gyroZ.toFixed(1)+'°/s';
    document.getElementById('tG').textContent=d.gpsValid?(d.lat.toFixed(7)+', '+d.lon.toFixed(7)):'NO FIX';
    var ms=['FL','FR','BR','BL'];
    var vs=[d.mFL,d.mFR,d.mBR,d.mBL];
    ms.forEach(function(m,i){
      document.getElementById('m'+m).textContent=vs[i];
      document.getElementById('b'+m).style.width=((vs[i]-1000)/10)+'%';
    });
    // status dots
    document.getElementById('dotA').className='dot '+(d.armed?'ga':'da');
    document.getElementById('stA').textContent=d.armed?(d.landing?'LANDING':'ARMED'):'DISARMED';
    document.getElementById('dotH').className='dot '+(d.hover?'gh':'dh');
    document.getElementById('stH').textContent=d.hover?'HOVER':'MANUAL';
    document.getElementById('stFs').style.display=d.landing?'inline':'none';
    // PID (load once)
    if(d.pid&&!window._pidLoaded){
      window._pidLoaded=true;
      ['rKp','rKi','rKd','pKp','pKi','pKd','yKp','yKi','yKd','aKp','aKi','aKd'].forEach(function(k){
        var el=document.getElementById(k);if(el)el.value=d.pid[k];
      });
    }
  }).catch(function(){});
}
function savePID(){
  var p={};
  ['rKp','rKi','rKd','pKp','pKi','pKd','yKp','yKi','yKd','aKp','aKi','aKd'].forEach(function(k){
    p[k]=parseFloat(document.getElementById(k).value)||0;
  });
  fetch('/pid',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(p)});
}
function doCalibrate(){
  fetch('/calibrate',{method:'POST'});
  alert('Calibration started — keep drone level and still for 2 seconds.');
}
function esc(action){
  fetch('/esc',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action:action})});
}
function setGpsTarget(){
  cmd.gpsTarget=parseInt(document.getElementById('gpsTarget').value||'-1');
  if(cmd.gpsTarget<0)cmd.gpsFollow=false;
  sendCmd();
}
function toggleGpsFollow(){
  cmd.gpsTarget=parseInt(document.getElementById('gpsTarget').value||'-1');
  if(cmd.gpsTarget<0){alert('Select a GPS point first.');return;}
  cmd.gpsFollow=!cmd.gpsFollow;
  if(cmd.gpsFollow){cmd.hover=false;hover=false;document.getElementById('btnH').className='hover-btn';}
  document.getElementById('gpsFollowBtn').className='gps-btn'+(cmd.gpsFollow?' on':'');
  sendCmd();
}
async function addCurrentGpsPoint(){
  var name=document.getElementById('gpsName').value||'CURRENT';
  var r=await fetch('/gps/add',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({mode:'current',name:name})}).catch(()=>null);
  if(r&&!r.ok)alert(await r.text());
  fetchGps();
}
async function addCustomGpsPoint(){
  var name=document.getElementById('gpsName').value||'POINT';
  var lat=parseFloat(document.getElementById('gpsLat').value);
  var lon=parseFloat(document.getElementById('gpsLon').value);
  if(isNaN(lat)||isNaN(lon)){alert('Enter latitude and longitude.');return;}
  var r=await fetch('/gps/add',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({mode:'custom',name:name,lat:lat,lon:lon})}).catch(()=>null);
  if(r&&!r.ok)alert(await r.text());
  fetchGps();
}
async function deleteGpsPoint(){
  var idx=parseInt(document.getElementById('gpsTarget').value||'-1');
  if(idx<0)return;
  if(!confirm('Delete selected GPS point?'))return;
  await fetch('/gps/delete',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({index:idx})}).catch(()=>{});
  cmd.gpsFollow=false;cmd.gpsTarget=-1;
  document.getElementById('gpsFollowBtn').className='gps-btn';
  fetchGps();sendCmd();
}
function fetchGps(){
  fetch('/gps').then(function(r){return r.json();}).then(function(d){
    document.getElementById('gpsFix').textContent=d.fix.valid?'FIX':'NO FIX';
    document.getElementById('gpsDist').textContent=d.nav.hasTarget?d.nav.distanceM.toFixed(1)+' m':'-- m';
    gpsPoints=d.points||[];
    var sel=document.getElementById('gpsTarget');
    var old=sel.value;
    sel.innerHTML='<option value="-1">NONE</option>';
    gpsPoints.forEach(function(p){
      var o=document.createElement('option');
      o.value=p.index;
      o.textContent=p.name+' '+p.lat.toFixed(6)+','+p.lon.toFixed(6);
      sel.appendChild(o);
    });
    sel.value=old||cmd.gpsTarget;
    if(sel.value==='')sel.value='-1';
    cmd.gpsTarget=parseInt(sel.value||'-1');
    document.getElementById('gpsFollowBtn').className='gps-btn'+(cmd.gpsFollow?' on':'');
  }).catch(function(){});
}
async function toggleLog(){
  var recording=document.getElementById('logBtn').dataset.recording==='true';
  await fetch(recording?'/log/stop':'/log/start',{method:'POST'}).catch(()=>{});
  updateLogStatus();
}
async function clearLog(){
  if(document.getElementById('logBtn').dataset.recording==='true'){
    alert('Stop recording first!'); return;
  }
  if(!confirm('Permanently delete flight_log.csv?'))return;
  await fetch('/log/clear',{method:'POST'}).catch(()=>{});
  updateLogStatus();
}
async function updateLogStatus(){
  try{
    var r=await fetch('/log/status');
    var d=await r.json();
    var btn=document.getElementById('logBtn');
    btn.textContent=d.isRecording?'Stop Recording':'Start Recording';
    btn.style.background=d.isRecording?'#e74c3c':'#2ecc71';
    btn.style.color='#000';
    btn.dataset.recording=d.isRecording;
    document.getElementById('dlBtn').disabled=d.isRecording;
    document.getElementById('clrBtn').disabled=d.isRecording;
    const pct = ((d.flashRemaining / (d.flashRemaining + d.fileSize)) * 100).toFixed(1);
    document.getElementById('flashInfo').textContent=
      `Flash Free: ${(d.flashRemaining/1024).toFixed(1)}KB | File: ${(d.fileSize/1024).toFixed(1)}KB`;
  }catch(e){}
}
setInterval(updateLogStatus,2000);
updateLogStatus();
// keep-alive for failsafe
setInterval(sendCmd,500);
setInterval(fetchTelem,100);
setInterval(fetchGps,1000);
fetchTelem();
fetchGps();
</script>
</body>
</html>
)HTML";

// ── Helpers ───────────────────────────────────────────────────────────────────
static String readBody(WebServer& srv) {
    return srv.arg("plain");
}

// ── Handler implementations ───────────────────────────────────────────────────
void DroneWebServer::serveRoot() {
    _srv.send_P(200, "text/html", DASHBOARD);
}

void DroneWebServer::serveTelemetry() {
    Telemetry t = *gTelem.load();
    GpsFix fix;
    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        fix = gGpsFix;
        xSemaphoreGive(gMutex);
    }

    char buf[768];
    snprintf(buf, sizeof(buf),
        "{\"roll\":%.2f,\"pitch\":%.2f,\"alt\":%.2f,\"gyroZ\":%.2f,"
        "\"armed\":%s,\"hover\":%s,\"landing\":%s,"
        "\"lat\":%.7f,\"lon\":%.7f,\"gpsValid\":%s,"
        "\"mFL\":%d,\"mFR\":%d,\"mBR\":%d,\"mBL\":%d,"
        "\"pid\":{\"rKp\":%.3f,\"rKi\":%.4f,\"rKd\":%.3f,"
        "\"pKp\":%.3f,\"pKi\":%.4f,\"pKd\":%.3f,"
        "\"yKp\":%.3f,\"yKi\":%.4f,\"yKd\":%.3f,"
        "\"aKp\":%.3f,\"aKi\":%.4f,\"aKd\":%.3f}}",
        t.roll, t.pitch, t.alt, t.gyroZ,
        t.armed ? "true" : "false",
        t.hover ? "true" : "false",
        t.landing ? "true" : "false",
        fix.lat, fix.lon, fix.valid ? "true" : "false",
        t.mFL, t.mFR, t.mBR, t.mBL,
        t.rKp, t.rKi, t.rKd,
        t.pKp, t.pKi, t.pKd,
        t.yKp, t.yKi, t.yKd,
        t.aKp, t.aKi, t.aKd);

    _srv.send(200, "application/json", buf);
}

void DroneWebServer::handleCmd() {
    StaticJsonDocument<256> doc;
    if (deserializeJson(doc, readBody(_srv)) != DeserializationError::Ok) {
        _srv.send(400, "text/plain", "bad json");
        return;
    }

    xSemaphoreTake(gCmdMutex, portMAX_DELAY);
    DroneCommand* current = gCmd.load();
    DroneCommand* next = (current == &gCmdBuffer[0]) ? &gCmdBuffer[1] : &gCmdBuffer[0];
    *next = *current;

    next->arm      = doc["arm"]      | false;
    next->hover    = doc["hover"]    | false;
    next->throttle = doc["throttle"] | 0.0f;
    next->roll     = doc["roll"]     | 0.0f;
    next->pitch    = doc["pitch"]    | 0.0f;
    next->yaw      = doc["yaw"]      | 0.0f;
    next->hoverAltCm = doc["hoverAltCm"] | 0.0f;
    next->gpsFollow = doc["gpsFollow"] | false;
    next->gpsTarget = doc["gpsTarget"] | -1;
    gCmd.store(next);
    xSemaphoreGive(gCmdMutex);
    gLastCmdMs.store(millis());

    _srv.send(200, "text/plain", "ok");
}

void DroneWebServer::serveGps() {
    GpsFix fix;
    GpsNavState nav;
    GpsWaypoint points[MAX_GPS_WAYPOINTS];

    if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        fix = gGpsFix;
        nav = gGpsNav;
        for (int i = 0; i < MAX_GPS_WAYPOINTS; i++) points[i] = gWaypoints[i];
        xSemaphoreGive(gMutex);
    }

    bool fresh = fix.valid && ((millis() - fix.lastFixMs) <= GPS_FIX_TIMEOUT_MS);
    String json = "{";
    json += "\"fix\":{\"valid\":";
    json += fresh ? "true" : "false";
    json += ",\"lat\":";
    json += String(fix.lat, 7);
    json += ",\"lon\":";
    json += String(fix.lon, 7);
    json += ",\"speedMps\":";
    json += String(fix.speedMps, 2);
    json += ",\"courseDeg\":";
    json += String(fix.courseDeg, 1);
    json += "},\"nav\":{\"follow\":";
    json += nav.follow ? "true" : "false";
    json += ",\"hasTarget\":";
    json += nav.hasTarget ? "true" : "false";
    json += ",\"target\":";
    json += nav.target;
    json += ",\"distanceM\":";
    json += String(nav.distanceM, 2);
    json += ",\"bearingDeg\":";
    json += String(nav.bearingDeg, 1);
    json += ",\"rollSp\":";
    json += String(nav.rollSp, 2);
    json += ",\"pitchSp\":";
    json += String(nav.pitchSp, 2);
    json += "},\"points\":[";
    bool first = true;
    for (int i = 0; i < MAX_GPS_WAYPOINTS; i++) {
        if (!points[i].used) continue;
        if (!first) json += ",";
        first = false;
        json += "{\"index\":";
        json += i;
        json += ",\"name\":\"";
        json += points[i].name;
        json += "\",\"lat\":";
        json += String(points[i].lat, 7);
        json += ",\"lon\":";
        json += String(points[i].lon, 7);
        json += "}";
    }
    json += "]}";
    _srv.send(200, "application/json", json);
}

void DroneWebServer::handleGpsAdd() {
    StaticJsonDocument<192> doc;
    if (deserializeJson(doc, readBody(_srv)) != DeserializationError::Ok) {
        _srv.send(400, "text/plain", "bad json");
        return;
    }

    const char* mode = doc["mode"] | "custom";
    const char* name = doc["name"] | "POINT";
    double lat = 0.0;
    double lon = 0.0;

    if (strcmp(mode, "current") == 0) {
        GpsFix fix;
        if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            fix = gGpsFix;
            xSemaphoreGive(gMutex);
        }
        if (!fix.valid || (millis() - fix.lastFixMs) > GPS_FIX_TIMEOUT_MS) {
            _srv.send(409, "text/plain", "no fresh gps fix");
            return;
        }
        lat = fix.lat;
        lon = fix.lon;
    } else {
        lat = doc["lat"] | 0.0;
        lon = doc["lon"] | 0.0;
    }

    if (!Gps.addWaypoint(name, lat, lon)) {
        _srv.send(400, "text/plain", "could not add point");
        return;
    }
    _srv.send(200, "text/plain", "ok");
}

void DroneWebServer::handleGpsDelete() {
    StaticJsonDocument<64> doc;
    if (deserializeJson(doc, readBody(_srv)) != DeserializationError::Ok) {
        _srv.send(400, "text/plain", "bad json");
        return;
    }
    int index = doc["index"] | -1;
    if (!Gps.deleteWaypoint(index)) {
        _srv.send(400, "text/plain", "bad index");
        return;
    }
    _srv.send(200, "text/plain", "ok");
}

void DroneWebServer::handlePID() {
    StaticJsonDocument<256> doc;
    if (deserializeJson(doc, readBody(_srv)) != DeserializationError::Ok) {
        _srv.send(400, "text/plain", "bad json");
        return;
    }

    xSemaphoreTake(gCmdMutex, portMAX_DELAY);
    DroneCommand* current = gCmd.load();
    DroneCommand* next = (current == &gCmdBuffer[0]) ? &gCmdBuffer[1] : &gCmdBuffer[0];
    *next = *current;

    next->pidUpdate.pending = true;
    next->pidUpdate.rKp = doc["rKp"] | 0.0f;
    next->pidUpdate.rKi = doc["rKi"] | 0.0f;
    next->pidUpdate.rKd = doc["rKd"] | 0.0f;
    next->pidUpdate.pKp = doc["pKp"] | 0.0f;
    next->pidUpdate.pKi = doc["pKi"] | 0.0f;
    next->pidUpdate.pKd = doc["pKd"] | 0.0f;
    next->pidUpdate.yKp = doc["yKp"] | 0.0f;
    next->pidUpdate.yKi = doc["yKi"] | 0.0f;
    next->pidUpdate.yKd = doc["yKd"] | 0.0f;
    next->pidUpdate.aKp = doc["aKp"] | 0.0f;
    next->pidUpdate.aKi = doc["aKi"] | 0.0f;
    next->pidUpdate.aKd = doc["aKd"] | 0.0f;
    gCmd.store(next);
    xSemaphoreGive(gCmdMutex);

    _srv.send(200, "text/plain", "ok");
}

void DroneWebServer::handleCalibrate() {
    xSemaphoreTake(gCmdMutex, portMAX_DELAY);
    DroneCommand* current = gCmd.load();
    DroneCommand* next = (current == &gCmdBuffer[0]) ? &gCmdBuffer[1] : &gCmdBuffer[0];
    *next = *current;

    next->calibrateLevel = true;
    gCmd.store(next);
    xSemaphoreGive(gCmdMutex);
    _srv.send(200, "text/plain", "ok");
}

void DroneWebServer::handleEsc() {
    StaticJsonDocument<64> doc;
    if (deserializeJson(doc, readBody(_srv)) != DeserializationError::Ok) {
        _srv.send(400, "text/plain", "bad json");
        return;
    }
    String action = doc["action"] | "";

    xSemaphoreTake(gCmdMutex, portMAX_DELAY);
    DroneCommand* current = gCmd.load();
    DroneCommand* next = (current == &gCmdBuffer[0]) ? &gCmdBuffer[1] : &gCmdBuffer[0];
    *next = *current;

    if (action == "enter") {
        next->escCalMode = true;
        next->escHigh = false;
        next->escLow  = false;
    } else if (action == "high") {
        next->escHigh = true;
        next->escLow  = false;
    } else if (action == "low") {
        next->escHigh = false;
        next->escLow  = true;
    } else if (action == "exit") {
        next->escCalMode = false;
        next->escHigh    = false;
        next->escLow     = false;
    }
    gCmd.store(next);
    xSemaphoreGive(gCmdMutex);

    _srv.send(200, "text/plain", "ok");
}

// ── Public API ────────────────────────────────────────────────────────────────
void DroneWebServer::begin() {
    IPAddress ip, gw, sub;
    ip.fromString(DRONE_AP_IP);
    gw  = ip;
    sub.fromString("255.255.255.0");

    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(ip, gw, sub);
    WiFi.softAP(WIFI_SSID, WIFI_PASSWORD, WIFI_CHANNEL);

    Serial.print("AP IP: ");
    Serial.println(WiFi.softAPIP());

    _srv.on("/",          HTTP_GET,  [this]() { serveRoot();       });
    _srv.on("/telemetry", HTTP_GET,  [this]() { serveTelemetry();  });
    _srv.on("/cmd",       HTTP_POST, [this]() { handleCmd();        });
    _srv.on("/pid",       HTTP_POST, [this]() { handlePID();        });
    _srv.on("/calibrate", HTTP_POST, [this]() { handleCalibrate();  });
    _srv.on("/esc",       HTTP_POST, [this]() { handleEsc();        });
    _srv.on("/gps",       HTTP_GET,  [this]() { serveGps();         });
    _srv.on("/gps/add",   HTTP_POST, [this]() { handleGpsAdd();     });
    _srv.on("/gps/delete",HTTP_POST, [this]() { handleGpsDelete();  });

    // ── Blackbox logger endpoints ─────────────────────────────────────────────
    _srv.on("/log/start", HTTP_POST, [this]() {
        if (!isLogging.load()) {
            xSemaphoreTake(gMutex, portMAX_DELAY);
            logFile = LittleFS.open("/flight_log.csv", "a");
            bool success = (bool)logFile;
            if (success && logFile.size() == 0) {
                logFile.println("timestamp,roll,pitch,yaw,spRoll,spPitch,spYaw,throttle,mFL,mFR,mBR,mBL,dt");
            }
            xSemaphoreGive(gMutex);
            
            if (success) {
                isLogging.store(true);
                _srv.send(200, "text/plain", "started");
            } else {
                _srv.send(500, "text/plain", "FS Error");
            }
        } else {
            _srv.send(200, "text/plain", "already recording");
        }
    });

    _srv.on("/log/stop", HTTP_POST, [this]() {
        isLogging.store(false);
        delay(50);  // let queue drain into loggerTask
        xSemaphoreTake(gMutex, portMAX_DELAY);
        if (logFile) { logFile.flush(); logFile.close(); }
        xSemaphoreGive(gMutex);
        _srv.send(200, "text/plain", "stopped");
    });

    _srv.on("/log/download", HTTP_GET, [this]() {
        xSemaphoreTake(gMutex, portMAX_DELAY);
        if (!LittleFS.exists("/flight_log.csv")) {
            xSemaphoreGive(gMutex);
            _srv.send(404, "text/plain", "no log file");
            return;
        }
        File f = LittleFS.open("/flight_log.csv", "r");
        _srv.sendHeader("Content-Disposition", "attachment; filename=\"flight_log.csv\"");
        _srv.streamFile(f, "text/csv");
        f.close();
        xSemaphoreGive(gMutex);
    });

    _srv.on("/log/clear", HTTP_POST, [this]() {
        if (isLogging.load()) {
            _srv.send(409, "text/plain", "stop recording first");
            return;
        }

        xSemaphoreTake(gMutex, portMAX_DELAY);
        if (logFile) {
            logFile.flush();
            logFile.close();
        }
        bool ok = true;
        if (LittleFS.exists("/flight_log.csv")) {
            ok = LittleFS.remove("/flight_log.csv");
        }
        xSemaphoreGive(gMutex);

        _srv.send(ok ? 200 : 500, "text/plain", ok ? "cleared" : "clear failed");
    });

    _srv.on("/log/status", HTTP_GET, [this]() {
        size_t used  = LittleFS.usedBytes();
        size_t total = LittleFS.totalBytes();
        size_t fsize = 0;
        xSemaphoreTake(gMutex, portMAX_DELAY);
        if (logFile) fsize = logFile.size();
        xSemaphoreGive(gMutex);
        char json[128];
        snprintf(json, sizeof(json),
            "{\"isRecording\":%s,\"fileSize\":%u,\"flashRemaining\":%u}",
            isLogging.load() ? "true" : "false",
            (unsigned)fsize,
            (unsigned)(total - used));
        _srv.send(200, "application/json", json);
    });

    _srv.begin();
}

void DroneWebServer::handle() {
    _srv.handleClient();
}
